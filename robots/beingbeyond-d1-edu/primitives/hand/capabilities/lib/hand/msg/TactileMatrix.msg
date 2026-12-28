# One finger's raw tactile matrix, with original SDK orientation preserved.
string finger          # thumb/index/middle/ring/pinky; SDK little maps to pinky
uint32 rows            # SDK row count (10 or 4)
uint32 cols            # SDK column count (4 or 10); rows*cols = 40
float64[] values       # row-major: values[row*cols+col]; -1 = missing cell
# Values are raw SDK readings, not normalized and not calibrated Newtons.
