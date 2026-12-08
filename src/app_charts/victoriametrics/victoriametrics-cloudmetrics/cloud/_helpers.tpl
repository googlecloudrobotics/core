{{/*
Shared helpers for primary/secondary region mode, vmagent-central, and write-route backend resolution.
*/}}

{{- define "victoriametrics-cloudmetrics.isSecondary" -}}
{{- if and (hasKey .Values "is_primary_region") (eq (toString .Values.is_primary_region) "false") -}}true{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.mcsExportEnabled" -}}
{{- if and (not (include "victoriametrics-cloudmetrics.isSecondary" .)) (eq (toString (.Values.has_additional_regions | default "")) "true") -}}true{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.centralConfigured" -}}
{{- $central := .Values.vmagentCentral | default dict -}}
{{- if or (not (hasKey $central "enabled")) $central.enabled -}}true{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.centralEnabled" -}}
{{- if and (not (include "victoriametrics-cloudmetrics.isSecondary" .)) (include "victoriametrics-cloudmetrics.centralConfigured" .) -}}true{{- end -}}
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
{{- if include "victoriametrics-cloudmetrics.centralConfigured" . -}}
vmagent-central
{{- else -}}
vminsert-vmc
{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetPort" -}}
{{- if include "victoriametrics-cloudmetrics.centralConfigured" . -}}
{{- include "victoriametrics-cloudmetrics.centralPort" . -}}
{{- else -}}
{{- include "victoriametrics-cloudmetrics.vminsertPort" . -}}
{{- end -}}
{{- end -}}

{{- define "victoriametrics-cloudmetrics.writeTargetPathPrefix" -}}
{{- if include "victoriametrics-cloudmetrics.centralConfigured" . -}}
{{- printf "%s/" (include "victoriametrics-cloudmetrics.centralPathPrefix" .) -}}
{{- else -}}
/insert/0/prometheus/
{{- end -}}
{{- end -}}
