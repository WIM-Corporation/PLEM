# ControllerSignalDescriptor.msg
# One telemetry signal advertised by the active controller's manifest.
string  name
uint8   type          # value type: BOOL=0 INT8=1 INT16=2 INT32=3 INT64=4 UINT8=5 UINT16=6 UINT32=7
                      # UINT64=8 FLOAT32=9 FLOAT64=10
uint16  count         # >=1 (per-joint signals use count=DOF)
