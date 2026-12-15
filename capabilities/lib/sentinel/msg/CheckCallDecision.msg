# Echo execution_id and the timing constant from CheckCallInput.
string execution_id
uint32 timing
uint32 effect
uint32 UNSPECIFIED=0
uint32 ALLOW=1
uint32 DENY=2
uint32 STOP=3

# BEFORE requires ALLOW or DENY. Only ALLOW can request further events.
# while_check requires after_check and a positive maximum gap between decisions.
bool while_check
bool after_check
uint32 max_silence_ms

# WHILE sends ALLOW or STOP. AFTER acknowledges completion with UNSPECIFIED.
# Optional check_id correlates one decision with Sentinel's audit records.
string check_id
string[] rule_ids
string[] messages
