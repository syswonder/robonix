# Each invocation gets a fresh ID. AFTER may reuse it on a new stream.
string execution_id
uint32 timing
uint32 UNSPECIFIED=0
uint32 BEFORE=1
uint32 WHILE=2
uint32 AFTER=3

# The initial stream starts with BEFORE. Executor evaluates arguments and verifies identity.
string plan_id
pilot/CapabilityCall call
bool identity_known
string user_id
string[] roles

# WHILE starts monitoring once, immediately before dispatch. Unix nanoseconds.
int64 started_at_ns

# AFTER carries the local terminal RtdlNodeState before result verification.
uint32 state
pilot/CapabilityCallResult result
# Required on AFTER only. Release an exclusion only for NOT_DISPATCHED or
# TERMINATION_CONFIRMED. A later confirmation repeats AFTER with the same execution_id.
uint32 dispatch_state  # DispatchState constants. UNSPECIFIED outside AFTER.
