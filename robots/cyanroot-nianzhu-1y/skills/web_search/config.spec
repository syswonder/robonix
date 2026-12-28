# Driver CMD_INIT configuration; values below are package defaults, not
# calibrated Nianzhu-1Y settings. Set overrides in robonix_manifest*.yaml.
# Invalid documented values fail initialization. See README.md and the
# configuration module for backend prerequisites and cross-field checks.
# Unknown keys are rejected. backend: deepseek or fake.
# Example override: {enabled: true, backend: fake, timezone: Asia/Shanghai}.
config:
  # bool; true / false.
  # Declare the tool to Atlas. Off: the model never sees it.
  enabled: false
  # str; `deepseek`, `fake`.
  # `fake` returns one canned result without network.
  backend: deepseek
  # str; https URL; plain http only to a loopback host.
  # Search URL.
  endpoint: https://api.deepseek.com/v1/tools/search
  # str; variable name.
  # Environment variable that holds the key.
  api_key_env: DEEPSEEK_API_KEY
  # float, seconds; 0.5 to 30.
  # Total time per search, DNS lookup included.
  timeout_s: 3.0
  # int; 1 to 100000.
  # Requests sent per day; the cost ceiling.
  daily_cap: 300
  # str; IANA zone name.
  # Zone for the daily reset and for result dates.
  timezone: UTC
  # int; 1 to 50.
  # Results asked from the backend.
  result_count: 5
  # int; 1 to 128.
  # Query is cut to this many characters after whitespace is collapsed.
  max_query_chars: 128
  # int; 200 to 4000.
  # Whole reply to the model is cut to this length.
  max_text_chars: 600
