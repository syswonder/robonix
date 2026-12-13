# A failed operation and the action a user can take.
uint8 INTERNAL=0
uint8 UNREACHABLE=1
uint8 AUTH_OR_CONFIG=2
uint8 TIMEOUT=3
uint8 BAD_RESPONSE=4
uint8 NOT_AVAILABLE=5
uint8 PRECONDITION=6
uint8 EXECUTION=7

string component
uint8 category
string summary
string hint
# Cause chain or a bounded excerpt of an invalid reply, without credentials.
string detail
# Empty when the sender does not know the deployment log location.
string log_path
