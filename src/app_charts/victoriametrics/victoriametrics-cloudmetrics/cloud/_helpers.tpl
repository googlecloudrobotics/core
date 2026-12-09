{{/*
Shared helpers for vmagent-central and write-route backend resolution.
*/}}

{{- define "victoriametrics-cloudmetrics.centralEnabled" -}}
{{- $central := .Values.vmagentCentral | default dict -}}
{{- if or (not (hasKey $central "enabled")) $central.enabled -}}true{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.centralPort" -}}
{{- $central := .Values.vmagentCentral | default dict -}}
{{- toString ($central.port | default 8429) -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.centralPathPrefix" -}}
/victoriametrics/cloud/vmagent-central
{{- end -}}

{{- define "victoriametrics-cloudmetrics.vminsertPort" -}}
{{- $vmcSpec := (.Values.vmcluster | default dict).spec | default dict -}}
{{- $vminsert := $vmcSpec.vminsert | default dict -}}
{{- toString ($vminsert.port | default 8480) -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetService" -}}
{{- if include "victoriametrics-cloudmetrics.centralEnabled" . -}}
vmagent-central
{{- else -}}
vminsert-vmc
{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetPort" -}}
{{- if include "victoriametrics-cloudmetrics.centralEnabled" . -}}
{{- include "victoriametrics-cloudmetrics.centralPort" . -}}
{{- else -}}
{{- include "victoriametrics-cloudmetrics.vminsertPort" . -}}
{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetPathPrefix" -}}
{{- if include "victoriametrics-cloudmetrics.centralEnabled" . -}}
{{- printf "%s/" (include "victoriametrics-cloudmetrics.centralPathPrefix" .) -}}
{{- else -}}
/insert/0/prometheus/
{{- end -}}
{{- end -}}
