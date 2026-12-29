# HTTP Relay Server

The http-relay-server multiplexes HTTP requests between user-clients and backends (robots) via a relay-client. It exists to make HTTP endpoints on robots accessible without requiring a public endpoint on the robot itself.

## How it works

It binds to a public endpoint accessible by both user-client and backend, and works together with a relay-client that's colocated with the backend. This allows multiple backends to be accessible through a single relay-server instance, and supports multiple concurrent user-clients.

```mermaid
flowchart LR
    subgraph "LAN (User)"
        user-client
    end

    subgraph Internet
        relay-server
    end

    subgraph "LAN (Robot)"
        relay-client
        backend
    end

    user-client -->|HTTP Request| relay-server
    %% Workaround https://github.com/mermaid-js/mermaid/issues/3208
    relay-server ~~~ relay-client -->|Poll | relay-server
    relay-client ~~~ relay-server
    relay-client -->|Forward Request| backend
```

The relay-server is multiplexing: It allows multiple relay-clients to
connect under unique names, each handling requests for a subpath of `/client`.
Alternatively (e.g. for gRPC connections) the backend can be selected by
omitting the client prefix and passing an `X-Server-Name` header. Paths under
`/server/` are reserved for relay-client endpoints.

### Sequence of operations

1. User-client makes request on `/client/$foo/$request`.
2. Relay-server assigns an ID and stores request (with path `$request`) in
   memory. It keeps the user-client's request pending.
3. Relay-client requests `/server/request?server=$foo`
4. Relay-server responds with stored request (or timeout if no request comes
   in within the next 30 sec).
5. Relay-client makes the stored request to backend.
6. Backend replies.
7. Relay-client posts backend's reply to `/server/response`.
8. Relay-server responds to client's request with backend's reply.

For some requests (e.g. `kubectl exec`), the backend responds with
`101 Switching Protocols`, resulting in the following operations:

1. Relay-server responds to client's request with backend's 101 reply.
2. User-client sends bytes from stdin to the relay-server.
3. Relay-client requests `/server/requeststream?id=$id`.
4. Relay-server responds with stdin bytes from client.
5. Relay-client sends stdin bytes to backend.
6. Backend sends stdout bytes to relay-client.
7. Relay-client posts stdout bytes to `/server/response`.
8. Relay-server sends stdout bytes to the client.

This simplified graphic shows the back-and-forth for an `exec` request:

```mermaid
sequenceDiagram
    participant user-client as user-client<br/>(kubectl exec)
    participant relay-server
    participant relay-client
    participant backend as backend<br/>(k8s apiserver)

    user-client->>relay-server: POST /exec
    relay-client->>relay-server: GET /request
    relay-server-->>relay-client: exec
    relay-client->>backend: POST /exec
    activate backend
    backend-->>relay-client: 101 Switching Protocols
    relay-client->>relay-server: POST /response (101)
    relay-server-->>user-client: 101 Switching Protocols
    
    user-client->>relay-server: stdin
    relay-client->>relay-server: POST /requeststream?id=$id
    relay-server-->>relay-client: stdin
    relay-client->>backend: stdin
    backend-->>relay-client: stdout
    deactivate backend
    relay-client->>relay-server: POST /response (stdout)
    relay-server-->>user-client: stdout
```

The relay-client side implementation is in `../http-relay-client`.

### WebSocket tunnel

With polling, the relay-server reads the whole request body before the
relay-client sees the request. Requests that keep their body open while they
read the response (client-streaming and interactive bidirectional gRPC) do not
work that way.

With `--enable_tunnel` the relay-server also accepts one persistent WebSocket per
relay-client on `/server/ws` (identified by the `X-Server-Name` header). Both
sides multiplex streams over it with
[yamux](https://github.com/hashicorp/yamux). The relay-server opens one
stream per user-client request and proxies the request over it as HTTP/2 (h2c),
falling back to HTTP/1.1 for protocol upgrades (such as WebSockets and SPDY), so
request and response bodies are streamed in both directions.

The relay-client keeps polling as well. For each request, the relay-server uses
the tunnel if the backend has one and polling otherwise, so relay-clients and
relay-servers with and without the tunnel work together.

Before it uses polling, the relay-server waits for a tunnel in two cases:

- The relay-client lost its tunnel less than `--tunnel_wait_timeout` ago.
  Requests wait until that time is over.
- The relay-server started less than `--tunnel_startup_wait_window` ago, so
  relay-clients may not have connected yet. Requests wait up to
  `--tunnel_wait_timeout`, also for relay-clients that only poll.

Polling is stateful: the relay-server keeps each request and its response in
memory, and the relay-client fetches and delivers them in separate HTTP
requests that it sends again when they fail. The tunnel is a pipe: what is in
flight when the connection is lost is gone, and nothing is sent again.

When the relay-server shuts down, it keeps serving for `--shutdown_delay` and
answers `/server/ws` with `503` meanwhile, so that relay-clients open their
tunnel to another instance. After that it closes the tunnels, which cuts off
the requests that are still open on them. Requests that are open with polling
fail as well: the relay-client cannot deliver their responses anymore once the
relay-server has stopped accepting connections.

The relay-server closes each tunnel after `--tunnel_max_age`, which cuts off the
requests that are still open on it. Relay-clients open the next tunnel after 70
to 80% of that time, and new requests use it from then on. A request that starts
just before that gets only the remaining 20 to 30%: 12 to 18 minutes with the
default of 1h. Increase `--tunnel_max_age` if long requests such as
`kubectl logs -f` or `kubectl exec` need more time.

Proxies between relay-client and relay-server must allow WebSocket upgrades on
`/server/ws` and connections that stay open. A proxy that limits the lifetime
of a connection cuts the tunnel, with the effect described above, each time the
limit is reached.

#### Metrics

The relay-server serves these OpenTelemetry metrics on `/metrics` next to the
`broker_*` polling metrics. None of them carry the relay-client name as a label.

| Metric | Meaning |
| --- | --- |
| `http_server_request_duration_seconds` | Histogram of user-client request duration by `relay_wire` (`"tunnel"` or `"polling"`), method, response status, and HTTP version. A tunnel failure before headers is a `502`; a request whose response is cut off mid-stream is not recorded here. |
| `http_server_request_body_size_bytes`, `http_server_response_body_size_bytes` | Histograms of request and response body sizes (buckets up to 32 MiB) for the same requests. |
| `relay_tunnel_sessions` | Open WebSocket tunnel sessions, including replaced sessions still draining in-flight requests. |
| `relay_tunnel_active_requests` | Requests currently open on WebSocket tunnels. |
| `relay_tunnel_duration_seconds` | Histogram of how long tunnels stayed open, recorded on close with `close_reason` (`peer_closed`, `replaced`, `max_age`, or `shutdown`). |
| `relay_tunnel_aborted_requests_total` | User requests disrupted by tunnel close, both pre-header (`502`) and mid-response cut-offs. |

## Tested capabilities

The http-relay-server was originally designed as a way to use kubectl against remote clusters.
It traverses firewalls by only making outbound requests to the public internet from both the user client (eg kubectl, browser) and the remote cluster.
It has been tested with the following traffic:

- HTTP 1.1 & 2 from web browsers (including bidirectional streaming with websockets)
- HTTP 1.1 from kubectl, including streaming response bodies for `kubectl logs`
- HTTP 1.1 chunked request bodies (`Transfer-Encoding: chunked` in the request header, buffered before relaying)
- SPDY from kubectl (via HTTP 101 Switching Protocols) for `kubectl exec`
- Unidirectional gRPC (HTTP2 cleartext and HTTP trailers)

With polling, streaming gRPC does not work in general as it tries to read the entire request body before forwarding the response.
In limited cases (where the client closes the request body before reading the response body) it may work.
With `--enable_tunnel`, streaming gRPC (server, client, and interactive bidirectional) is streamed over the WebSocket tunnel.

## Flags

- `--port`: Port number to listen on (default: 80).
- `--block_size`: Size of i/o buffer in bytes (default: 10240).
- `--inactive_request_timeout`: Timeout for inactive requests (default: 60s). In particular, this sets a limit on how long the backend can wait before writing headers and the response status.
- `--shutdown_delay`: How long to keep accepting HTTP requests after SIGTERM, so that load balancers can stop sending new ones (default: 2s). With `--enable_tunnel`, `/server/ws` returns `503` meanwhile. The delay comes on top of the 20s that open requests get to finish, so keep the sum below the pod's `terminationGracePeriodSeconds` (30s by default).
- `--enable_tunnel`: Accept WebSocket tunnels from relay clients (default: false). If false, relay clients fall back to polling. See [WebSocket tunnel](#websocket-tunnel).
- `--tunnel_wait_timeout`: How long requests wait for a WebSocket tunnel after the relay-client lost its tunnel or the relay-server started (default: 10s; `<= 0` disables waiting).
- `--tunnel_startup_wait_window`: How long after the relay-server started requests wait for relay-clients that have not opened a tunnel yet (default: 30s; `<= 0` disables waiting on startup).
- `--tunnel_max_age`: Maximum age of a WebSocket tunnel before the server closes it (default: 1h; `<= 0` disables the limit). Advertised on the handshake response so relay clients rotate before it expires.

## Configuration

### Nginx Timeout

If you are running the relay server behind Nginx, ensure that the proxy read timeout on Nginx is set such that Nginx doesn't time out before the http-relay-server does.

Specifically, the `nginx.ingress.kubernetes.io/proxy-read-timeout` annotation (or `proxy_read_timeout` directive in nginx config) should be set to a value larger than `--inactive_request_timeout`.

For example, if `--inactive_request_timeout` is set to `60s`, you might set `nginx.ingress.kubernetes.io/proxy-read-timeout` to `75s`.

## Scalability considerations

### Single instance capacity and resource usage

A single `http-relay-server` instance is lightweight and can handle a large number of concurrent connections because it relies on Go's non-blocking I/O and goroutines.

- **Idle / long-polling backends:** Each connected `http-relay-client` maintains a long-polling request (`/server/request`). An idle backend holds only a minimal in-memory state entry ([backendState](server/broker.go#L130-L133)) and one goroutine (~2–8 KB of stack memory). Thus, 1,000 idle backends require ~5–10 MB of RAM, and 10,000 idle backends require less than 100 MB of RAM.
- **Active requests and streaming:** In-flight requests allocate a [pendingResponse](server/broker.go#L93-L115) tracking object and unbuffered channels. Memory consumption for streaming traffic is bounded by the chunk size (the relay client defaults to 1 MB max chunks and 64 KB I/O blocks) and the network buffers for active transfers. For typical workloads with tens to hundreds of concurrent active requests, memory usage remains modest (tens of megabytes).
- **Resource recommendation:** The default deployment requests `16Mi` memory and `100m` CPU. For production environments handling hundreds of active streams or thousands of connected robots, allocating 512 MB to 1 GB of memory and 1–2 CPU cores provides ample headroom.

### System, socket, and infrastructure limits

When scaling to thousands of concurrent connections or high throughput, consider the following non-memory limits:

- **File descriptors & sockets:** Each open TCP connection (from user clients, long-polling robot clients, or ingress proxies) consumes an OS file descriptor. Ensure the container and host `ulimit -n` is configured with sufficient headroom (e.g., 65,535) to prevent `too many open files` errors.
- **Kernel TCP socket memory:** Outside the Go heap, the Linux kernel allocates read/write buffers (`rmem`/`wmem`) for each open TCP socket. For 10,000+ persistent connections, kernel socket memory can consume several hundred megabytes of system RAM.
- **Connection churn from long-polling:** Relay clients time out and re-poll every 30 seconds. A large fleet (e.g., 10,000 robots) generates a baseline of ~333 requests/sec just for idle polling. Ensure reverse proxies and Ingress controllers allow HTTP keep-alive connections to avoid exhausting ephemeral ports or conntrack table entries (`nf_conntrack_max`) with rapid TCP/TLS handshakes.
- **HTTP/2 stream concurrency:** Go's HTTP/2 server (`h2c`) defaults to a maximum of 250 concurrent streams per HTTP/2 TCP connection (`MaxConcurrentStreams`). If a single client or proxy multiplexes more than 250 simultaneous requests over one HTTP/2 connection, additional streams will be queued.
- **In-memory statefulness:** The server stores request-matching state in local memory ([broker](server/broker.go#L135-L139)). A user request and the corresponding robot's long-polling connection must reach the exact same `http-relay-server` process.
- **CPU & GC overhead:** Heavy streaming data or high request rates cause CPU load from Protobuf serialization, HTTP/2 framing, and Go garbage collection from frequent byte slice allocations.

### Scaling strategies

Because `http-relay-server` maintains routing state in memory, you cannot simply scale a single deployment horizontally behind a naive round-robin load balancer. To scale beyond a single instance, use **sharding**:

1. **Functional Sharding (by API / Traffic Type):**
   - Run separate relay server instances for different traffic profiles (e.g., one instance for low-latency Kubernetes API / control-plane RPCs, and another instance for high-throughput streaming such as `kubectl exec`, logs, or media streams).
   - Configure Kubernetes Ingress or Gateway API ([HTTPRoute](../../../app_charts/k8s-relay/cloud/http-route.yaml#L4-L86)) to route different URL paths or prefixes to the respective relay server service.
   - This isolates critical control plane traffic from being starved or delayed by high-bandwidth streaming transfers.

2. **Fleet / Tenant Sharding (by Backend / Robot):**
   - Partition robots across multiple relay server instances (e.g., shard by robot name, cluster, or tenant).
   - Configure each robot's `http-relay-client` with `--relay_prefix` or `--relay_address` pointing to its designated relay server shard.
   - Route user traffic to the appropriate shard using distinct hostnames (e.g., `relay-shard1.example.com`) or path prefixes.
