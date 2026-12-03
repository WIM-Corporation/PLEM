# ControllerParamDescriptor.msg
# One tunable parameter advertised by the active controller's manifest.
string  name
uint8   type          # value type: BOOL=0 INT8=1 INT16=2 INT32=3 INT64=4 UINT8=5 UINT16=6 UINT32=7
                      # UINT64=8 FLOAT32=9 FLOAT64=10
uint16  count         # >=1 (per-joint params use count=DOF)
bool    has_bounds
float64 min
float64 max
float64[] current     # live per-slot value when the manifest was built (size==count, or empty if unknown).
                      # Lets a client show the controller's current value straight from the manifest,
                      # without a separate get_parameters call. Empty (a plugin that did not provide
                      # defaults) = unknown; the client falls back.
