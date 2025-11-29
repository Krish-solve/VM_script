from pymodbus.server.sync import StartSerialServer
from pymodbus.datastore import ModbusSlaveContext, ModbusServerContext
from pymodbus.datastore import ModbusSequentialDataBlock
from pymodbus.device import ModbusDeviceIdentification
from pymodbus.transaction import ModbusRtuFramer
import time,threading

store = ModbusSlaveContext(
    hr=ModbusSequentialDataBlock(0, [0] * 24),
    di=ModbusSequentialDataBlock(7, [0] * 8),
)
context = ModbusServerContext(slaves=store, single=True)
identity = ModbusDeviceIdentification()
identity.VendorName = "Krish Virtual Device"
identity.ProductName = "Modbus RTU Virtual Slave"
identity.MajorMinorRevision = "1.0"
def to_regs(x):
    return [(x >> 16) & 0xFFFF, x & 0xFFFF]
def cont_polling():
    while True:
        ui_values=[1,2,3,4,5,6,7,8]
        offset = 8
        for v in ui_values:
                high, low = to_regs(v)
                store.setValues(3, offset, [high, low])
                offset += 2
        di_values=[1,1,1,1,1,1,1,1]
        store.setValues(5,7,di_values)
        print("di_vlaues",di_values)
        time.sleep(0.5)
def run_server():
     StartSerialServer(
        context=context,
        identity=identity,
        framer=ModbusRtuFramer,
        port="COM11",
        baudrate=9600,
        bytesize=8,
        stopbits=1,
        parity="N",
    )
if __name__ == "__main__":
    threading.Thread(target=run_server, daemon=True).start()
    threading.Thread(target=cont_polling, daemon=True).start()
    while True:
        time.sleep(1)

