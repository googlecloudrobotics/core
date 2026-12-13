locals {
  # Match ingress/gateway access-log containers across all GKE clusters in the
  # project (including additional-region clusters) without catching unrelated
  # application containers.
  remote_access_log_filter = format(
    "resource.type=\"k8s_container\" AND (%s)",
    join(" OR ", [
      "resource.labels.container_name=\"nginx-ingress-controller\"",
      "resource.labels.container_name=\"oauth2-proxy\"",
      "(resource.labels.namespace_name=\"envoy-gateway-system\" AND resource.labels.container_name=\"envoy\")",
      "(resource.labels.namespace_name=\"default\" AND resource.labels.container_name=\"nginx\" AND resource.labels.pod_name=~\"^nginx-ingress-controller-shield-\")",
    ]),
  )
}

# New log bucket with short TTL for access logs
resource "google_logging_project_bucket_config" "remote_access_bucket" {
  project        = data.google_project.project.project_id
  location       = "global"
  retention_days = 2
  bucket_id      = "RemoteAccess"
}

# Log all access logs to this dedicated bucket
resource "google_logging_project_sink" "remote_access_sink" {
  name                   = "remote-access-sink"
  destination            = "logging.googleapis.com/projects/${var.id}/locations/global/buckets/RemoteAccess"
  filter                 = local.remote_access_log_filter
  unique_writer_identity = true
}

# Don't store access logs in "_Default" bucket anymore
resource "google_logging_project_exclusion" "remote_access_exclusion" {
  name   = "remote-access-exclusion"
  filter = local.remote_access_log_filter
}
