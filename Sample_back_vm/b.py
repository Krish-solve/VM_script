from fastapi import FastAPI
import uvicorn
import threading
import time,struct
from pydantic import BaseModel
from fastapi.middleware.cors import CORSMiddleware
import math
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext, ModbusSequentialDataBlock
from pymodbus.server.sync import StartSerialServer
from pymodbus.device import ModbusDeviceIdentification
from pymodbus.transaction import ModbusRtuFramer
app = FastAPI()

# CORS FIX
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],      
    allow_credentials=True,
    allow_methods=["*"],      
    allow_headers=["*"],
)
frontend_data = {
    "ai": [0.0]*8,
    "di": [0]*8
}
store = ModbusSlaveContext(
    co=ModbusSequentialDataBlock(0, [0] * 100),   # Digital Output (coil)
    di=ModbusSequentialDataBlock(0, [0] * 100),   # Digital Input
    hr=ModbusSequentialDataBlock(0, [0] * 100),   # Analog Output (holding registers)
    ir=ModbusSequentialDataBlock(0, [0] * 100),   # Analog Input
)
context = ModbusServerContext(slaves=store, single=True)

def to_regs(x):
     b = struct.pack(">f", float(x))
     return struct.unpack(">HH", b)

def update_registers_continuously():
    while True:
        offset = 8
        for v in frontend_data["ai"]:
            high, low = to_regs(v)
            store.setValues(3, offset, [high, low])
            offset += 2

        store.setValues(1, 7, frontend_data["di"])
        time.sleep(0.1)
# def receive_from_master():
#     global co,hr
#     old_co = [0] * 6
#     old_hr = [0] * 4
#     while True:
#         co = context[0].getValues(1, 0, count=8)
#         hr = context[0].getValues(3, 0, count=6)
#         for i in range(6):
#             if co[i] != old_co[i]:
#                 print(f"Received Digital Output from master: CO[{i}] = {co[i]}")
#         for i in range(4):
#               if hr[i] != old_hr[i]:
#                 print(f"Received Analog Output from master: HR[{i}] = {hr[i]}")
#         old_co = co[:]
#         old_hr = hr[:]
#         time.sleep(0.1)


threading.Thread(target=update_registers_continuously, daemon=True).start()

# threading.Thread(target=receive_from_master,daemon=True).start()

class UpdateModel(BaseModel):
    ai: list[float]
    di: list[int]

@app.post("/update/ai")
async def update_values(data: UpdateModel):
    frontend_data["ai"] = data.ai
    frontend_data["di"] = data.di
    print("frontend--",frontend_data["ai"])
    print("digital--",frontend_data["di"])
    return {"msg": "updated"}

@app.get("/update/ao")
def update_ao():
    global ao_modes, ao_values

    # Read AO mode registers (40024–40027)
    ao_modes = context[0].getValues(3, 24, count=4)

    ao_raw = context[0].getValues(3, 28, count=8)
    do_raw=context[0].getValues(1,0,count=6)
    def regs_to_float(high, low):
        raw = (high << 16) | low
        return struct.unpack('>f', raw.to_bytes(4, 'big'))[0]

    ao_values = [
        regs_to_float(ao_raw[0], ao_raw[1]),
        regs_to_float(ao_raw[2], ao_raw[3]),
        regs_to_float(ao_raw[4], ao_raw[5]),
        regs_to_float(ao_raw[6], ao_raw[7])
    ]
  

    return {
        "modes": ao_modes,
        "values": ao_values,
        "do":do_raw
    }
def start_fastapi():
    uvicorn.run(app, host="0.0.0.0", port=8000)
threading.Thread(target=start_fastapi, daemon=True).start()
identity = ModbusDeviceIdentification()
identity.VendorName = "Krish Virtual Device"
identity.ProductName = "Modbus RTU Virtual Slave"
identity.MajorMinorRevision = "1.0"

print("Starting Modbus on COM11...")

StartSerialServer(
    context=context,
    framer=ModbusRtuFramer,
    identity=identity,
    port="COM11",
    baudrate=9600,
    stopbits=1,
    bytesize=8,
    parity="N",
    timeout=0.5,
    modbus_io_timeout=0.2
)
