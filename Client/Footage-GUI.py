import cv2
import zmq
import base64
import numpy as np
import time
import sys
from ip_utils import get_ip_address

# GUI.py captures this process through a pipe. On Windows that pipe uses
# cp1252, so a Unicode mark in a print would kill the video window.
for _stream in (sys.stdout, sys.stderr):
	if hasattr(_stream, "reconfigure"):
		_stream.reconfigure(errors="replace")

# Import IP address from IP.txt
ip_adr = get_ip_address()
print(f"Connecting to video stream @ {ip_adr}:5555")

context = zmq.Context()
footage_socket = context.socket(zmq.SUB)  # Changed from PAIR to SUB

# Set high-water mark to prevent buffering old frames
footage_socket.setsockopt(zmq.RCVHWM, 1)

# Retry mechanism with exponential backoff
# Increased retries to handle SSH tunnel startup delays
max_retries = 15
retry_delays = [0.5, 0.5, 1.0, 1.0, 1.5, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 5.0, 5.0, 5.0, 5.0]  # Total ~45s
connected = False

for attempt in range(max_retries):
	try:
		print(f"Connection attempt {attempt + 1}/{max_retries}...")
		footage_socket.connect(f'tcp://{ip_adr}:5555')
		footage_socket.setsockopt_string(zmq.SUBSCRIBE, '')  # Subscribe to all messages

		# Give ZMQ time to establish subscription (avoid "slow joiner" problem)
		time.sleep(0.3)

		# Test if connection works by polling
		if footage_socket.poll(timeout=500):  # Wait 500ms for first message
			print("OK Connected to video stream, first frame available")
			connected = True
			break
		else:
			print("WARN Connected but no frames yet, continuing...")
			connected = True
			break

	except Exception as e:
		print(f"FAIL Connection attempt {attempt + 1} failed: {e}")
		if attempt < max_retries - 1:
			delay = retry_delays[attempt]
			print(f"   Retrying in {delay}s...")
			time.sleep(delay)
		else:
			print(f"FAIL Failed to connect after {max_retries} attempts (~45s)")
			print("   This is usually caused by:")
			print("   - SSH tunnel not ready yet (try starting GUI again)")
			print("   - Server video stream not running")
			print("   - Port 5555 blocked by firewall")
			print("   -> Exiting video window. Main GUI will continue to work.")
			sys.exit(1)

if connected:
	print("Connected to video stream, waiting for frames...")

cv2.namedWindow('Stream',flags=cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
cv2.resizeWindow('Stream',width=640,height=480)
font = cv2.FONT_HERSHEY_SIMPLEX

print("Starting video receive loop...")
frame_count = 0
try:
	while True:
		try:
			# Check if message is available (non-blocking check)
			if footage_socket.poll(timeout=1000):  # Wait up to 1 second
				frame = footage_socket.recv_string()
				frame_count += 1
				if frame_count % 30 == 0:  # Log every 30 frames
					print(f"Received frame {frame_count}")

				img = base64.b64decode(frame)
				npimg = np.frombuffer(img, dtype=np.uint8)
				source = cv2.imdecode(npimg, 1)
				cv2.imshow("Stream", source)
				cv2.waitKey(1)
			else:
				print("WARN Timeout waiting for video frame")
		except zmq.error.Again:
			print("WARN No message available (ZMQ Again)")
			time.sleep(0.1)
		except Exception as e:
			print(f"FAIL Error in video receive loop: {e}")
			import traceback
			traceback.print_exc()
			time.sleep(0.1)
except KeyboardInterrupt:
	print("\nOK Video stream stopped by user")
finally:
	cv2.destroyAllWindows()
	footage_socket.close()
	context.term()
	print("OK Cleanup complete")
