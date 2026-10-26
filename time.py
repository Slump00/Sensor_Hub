import socket
from datetime import datetime

# 0.0.0.0 listens on all available network interfaces
UDP_IP = "0.0.0.0" 
UDP_PORT = 5005

# Create a UDP socket
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))

print(f"Listening for ESP32 UDP packets on port {UDP_PORT}...")
print("Press Ctrl+C to stop.\n")

try:
    while True:
        # Receive data (buffer size 1024 bytes)
        data, addr = sock.recvfrom(1024)
        timestamp_str = data.decode('utf-8')
        
        try:
            unix_time = int(timestamp_str)
            # Convert to local readable time to verify accuracy
            readable_time = datetime.fromtimestamp(unix_time).strftime('%Y-%m-%d %H:%M:%S')
            
            # Print with \r to overwrite the line continually
            print(f"\r[ESP32: {addr[0]}] UNIX Time: {unix_time} -> {readable_time}", end="", flush=True)
            
        except ValueError:
            print(f"\nInvalid data received: {timestamp_str}")
            
except KeyboardInterrupt:
    print("\n\nReceiver stopped by user.")
finally:
    sock.close()