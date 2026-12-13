# SessionState: ACTIVE=0 COMPLETED=1 FAILED=2 WAITING_INPUT=3
string session_id
uint32 state
string message
# Present for diagnosed failures. Keep message readable for older clients.
module_health/Failure failure
