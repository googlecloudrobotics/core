{{/*
Shared helpers for vmagent-router, vmagent-central, and write-route backend resolution.
*/}}

{{- define "victoriametrics-cloudmetrics.centralEnabled" -}}
{{- $central := .Values.vmagentCentral | default dict -}}
{{- if or (not (hasKey $central "enabled")) $central.enabled -}}true{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.routerEnabled" -}}
{{- $router := .Values.vmagentRouter | default dict -}}
{{- if and (include "victoriametrics-cloudmetrics.centralEnabled" .) (or (not (hasKey $router "enabled")) $router.enabled) -}}true{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.routerPort" -}}
{{- $router := .Values.vmagentRouter | default dict -}}
{{- toString ($router.port | default 8429) -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.routerPathPrefix" -}}
/victoriametrics/cloud/vmagent-router
{{- end -}}

{{- define "victoriametrics-cloudmetrics.centralPort" -}}
{{- $central := .Values.vmagentCentral | default dict -}}
{{- toString ($central.port | default 8429) -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.centralPathPrefix" -}}
/victoriametrics/cloud/vmagent-central
{{- end -}}

{{- define "victoriametrics-cloudmetrics.vminsertPort" -}}
{{- toString ((dig "spec" "vminsert" "port" "" (.Values.vmcluster | default dict)) | default 8480) -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetService" -}}
{{- if include "victoriametrics-cloudmetrics.routerEnabled" . -}}
vmagent-router
{{- else if include "victoriametrics-cloudmetrics.centralEnabled" . -}}
vmagent-central
{{- else -}}
vminsert-vmc
{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetPort" -}}
{{- if include "victoriametrics-cloudmetrics.routerEnabled" . -}}
{{- include "victoriametrics-cloudmetrics.routerPort" . -}}
{{- else if include "victoriametrics-cloudmetrics.centralEnabled" . -}}
{{- include "victoriametrics-cloudmetrics.centralPort" . -}}
{{- else -}}
{{- include "victoriametrics-cloudmetrics.vminsertPort" . -}}
{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetPathPrefix" -}}
{{- if include "victoriametrics-cloudmetrics.routerEnabled" . -}}
{{- printf "%s/" (include "victoriametrics-cloudmetrics.routerPathPrefix" .) -}}
{{- else if include "victoriametrics-cloudmetrics.centralEnabled" . -}}
{{- printf "%s/" (include "victoriametrics-cloudmetrics.centralPathPrefix" .) -}}
{{- else -}}
/insert/0/prometheus/
{{- end -}}
{{- end -}}
