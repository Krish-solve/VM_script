import serial
import ctypes
import os
import subprocess
# Load C library
subprocess.check_call("gcc -shared -o c.dll Vm.c", shell=True)
dll_path = os.path.abspath("c.dll")
print("DLL path:", dll_path)
lib =ctypes.CDLL(dll_path)
print("lib---",lib)
lib.my_special_function.argtypes = [ctypes.c_char_p]
lib.my_special_function.restype  = ctypes.c_int

def is_hex_string(s):
    s = s.strip()
    if s.startswith(("0x", "0X")):
        s = s[2:]
    if len(s) == 0:
        return False
    return all(c in "0123456789abcdefABCDEF" for c in s)
ser = serial.Serial('COM11', 9600)  
a=[]
while True:
    data = ser.readline().decode().strip()
    print("Received:", data)
    if is_hex_string(data):
        print("HEX detected → sending to C")
        result = lib.vm_execute(data.encode())
        a.append(result)
        print("C returned:", result)
        print("a-Array---",a)
        print()
    else:
        print("Not HEX → ignored\n")
