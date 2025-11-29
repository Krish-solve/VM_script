import serial
import time

s = serial.Serial("COM12", 9600)

hex_values = [
    "1A3F",
    "4B7D",
    "AB12",
    "00FF",
    "F00D",
    "DEAD",
    "BEEF",
    "CAFE"
]
a=[]

for value in hex_values:
    s.write((value + "\n").encode())
    print("Sent:", value)
    time.sleep(0.5)
