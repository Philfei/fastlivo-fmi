#!/usr/bin/env python3

import zmq
import time
import os
import glob
import re
import sys
import threading
import struct
from pathlib import Path
from tqdm import tqdm

# Add protobuf directory to path
sys.path.append(str(Path(__file__).parent.parent / "protobuf"))

# Import protobuf messages
import GnssMsg_pb2
import ImuMsg_pb2
import LivoxMsg_pb2
import RawImageMsg_pb2

# Define endpoints and topics
LIDAR_ENDPOINT = "ipc:///tmp/lidar_data"
IMU_ENDPOINT = "ipc:///tmp/livox_imu_data"
GNSS_ENDPOINT = "ipc:///tmp/gnss_data"
# CAM_ENDPOINT = "tcp://192.168.10.1:6060"
CAM_ENDPOINT = "tcp://127.0.0.1:6060"

LIDAR_TOPIC = "lidar_topic"
IMU_TOPIC = "imu_topic"
GNSS_TOPIC = "rtk_topic"
CAM_TOPIC = "camera/compressed"

class DataFile:
    """Represents a data file with timestamp and sensor type"""
    def __init__(self, filepath, timestamp, sensor_type):
        self.filepath = filepath
        self.timestamp = timestamp
        self.sensor_type = sensor_type
    
    def __lt__(self, other):
        return self.timestamp < other.timestamp

class ZMQPublisher:
    def __init__(self, data_dir):
        self.data_dir = data_dir
        self.context = zmq.Context()
        
        # Create publishers for each sensor type
        self.lidar_socket = self.context.socket(zmq.PUB)
        self.imu_socket = self.context.socket(zmq.PUB)
        self.gnss_socket = self.context.socket(zmq.PUB)
        self.cam_socket = self.context.socket(zmq.PUB)

        # Bind to endpoints
        self.lidar_socket.bind(LIDAR_ENDPOINT)
        self.imu_socket.bind(IMU_ENDPOINT)
        self.gnss_socket.bind(GNSS_ENDPOINT)
        self.cam_socket.bind(CAM_ENDPOINT)
        
        print(f"ZMQ Publisher started:")
        print(f"  LiDAR: {LIDAR_ENDPOINT}")
        print(f"  IMU: {IMU_ENDPOINT}")
        print(f"  GNSS: {GNSS_ENDPOINT}")
        print(f"  CAM: {CAM_ENDPOINT}")
        
        # Load and sort data files
        self.data_files = self._load_data_files()
        print(f"Loaded {len(self.data_files)} data files")
        
    def _extract_timestamp_from_filename(self, filename):
        """Extract timestamp from filename"""
        # For GNSS: 1754018081_400000000.pb -> 1754018081.400000000
        # For IMU: 1754018082_336000000_1s_chunk.pb -> 1754018082.336000000
        # For LiDAR: 1754018082_272163996.pb -> 1754018082.272163996
        
        timestamp_match = re.match(r'(\d+)_(\d+)', filename)
        if timestamp_match:
            seconds = int(timestamp_match.group(1))
            nanoseconds = int(timestamp_match.group(2))
            return seconds + nanoseconds / 1e9
        return 0.0
    
    def _load_data_files(self):
        """Load and sort all data files by timestamp"""
        data_files = []
        
        # Load GNSS files
        gnss_dir = os.path.join(self.data_dir, "gnss")
        if os.path.exists(gnss_dir):
            for filepath in glob.glob(os.path.join(gnss_dir, "*.pb")):
                filename = os.path.basename(filepath)
                timestamp = self._extract_timestamp_from_filename(filename)
                data_files.append(DataFile(filepath, timestamp, "gnss"))
        
        # Load IMU files
        imu_dir = os.path.join(self.data_dir, "imu")
        if os.path.exists(imu_dir):
            for filepath in glob.glob(os.path.join(imu_dir, "*.pb")):
                filename = os.path.basename(filepath)
                timestamp = self._extract_timestamp_from_filename(filename)
                data_files.append(DataFile(filepath, timestamp, "imu"))
        
        # Load LiDAR files
        lidar_dir = os.path.join(self.data_dir, "lidar")
        if os.path.exists(lidar_dir):
            for filepath in glob.glob(os.path.join(lidar_dir, "*.pb")):
                filename = os.path.basename(filepath)
                timestamp = self._extract_timestamp_from_filename(filename)
                data_files.append(DataFile(filepath, timestamp, "lidar"))
        
        # Load camera files
        cam_dir = os.path.join(self.data_dir, "camera")
        if os.path.exists(cam_dir):
            for filepath in glob.glob(os.path.join(cam_dir, "*.pb")):
                filename = os.path.basename(filepath)
                timestamp = self._extract_timestamp_from_filename(filename)
                data_files.append(DataFile(filepath, timestamp, "camera"))

        # Sort by timestamp
        data_files.sort()
        return data_files
    
    def _publish_gnss_data(self, filepath, fake_gnss=False):
        """Read and publish GNSS data"""
        try:
            with open(filepath, 'rb') as f:
                gnss_msg = GnssMsg_pb2.GnssMsg()
                gnss_msg.ParseFromString(f.read())
                if fake_gnss:
                    print(f"Fake GNSS message publishing")
                    gnss_msg.blh_std[0] = 1e6
                
                # Serialize message
                data = gnss_msg.SerializeToString()
                
                # Publish with topic
                self.gnss_socket.send_multipart([GNSS_TOPIC.encode(), data])
                # print(f"Published GNSS data: {os.path.basename(filepath)}")
                
        except Exception as e:
            print(f"Error publishing GNSS data from {filepath}: {e}")
    
    def _read_size_prefixed_protobuf_messages(self, file_path):
        """Read multiple size-prefixed protobuf messages from a single file"""
        messages = []
        try:
            with open(file_path, 'rb') as f:
                data = f.read()
            
            # Read size-prefixed messages
            position = 0
            message_count = 0
            
            while position < len(data):
                # Check if we have enough data for a size prefix (4 bytes)
                if position + 4 > len(data):
                    break
                
                # Read message size (4-byte little-endian integer)
                message_size = struct.unpack('<I', data[position:position + 4])[0]
                position += 4
                
                # Check if we have enough data for the message
                if position + message_size > len(data):
                    print(f"    Warning: Incomplete message at end of file")
                    break
                
                # Extract the message data
                message_data = data[position:position + message_size]
                messages.append(message_data)
                position += message_size
                message_count += 1
            
        except Exception as e:
            print(f"Error reading file {file_path}: {e}")
            
        return messages

    def _publish_imu_data(self, filepath):
        """Read and publish IMU data from chunk file with size-prefixed messages"""
        try:
            # Read all protobuf messages from the chunk file
            messages = self._read_size_prefixed_protobuf_messages(filepath)
            
            if not messages:
                print(f"Warning: No valid messages found in {filepath}")
                return
            
            # Process each message
            successful_messages = 0
            for i, pb_data in enumerate(messages):
                try:
                    # Parse protobuf message
                    imu_msg = ImuMsg_pb2.ImuMsg()
                    imu_msg.ParseFromString(pb_data)
                    
                    # Serialize message for publishing
                    msg_data = imu_msg.SerializeToString()
                    
                    # Publish with topic
                    self.imu_socket.send_multipart([IMU_TOPIC.encode(), msg_data])
                    successful_messages += 1
                    
                except Exception as e:
                    print(f"Error processing IMU message {i} from {filepath}: {e}")
                    continue
            
            # print(f"Published {successful_messages} IMU messages from: {os.path.basename(filepath)}")
                        
        except Exception as e:
            print(f"Error publishing IMU data from {filepath}: {e}")
    
    def _publish_lidar_data(self, filepath):
        """Read and publish LiDAR data"""
        try:
            with open(filepath, 'rb') as f:
                lidar_msg = LivoxMsg_pb2.LivoxCustomMsg()
                lidar_msg.ParseFromString(f.read())
                
                # Serialize message
                data = lidar_msg.SerializeToString()
                
                # Publish with topic
                self.lidar_socket.send_multipart([LIDAR_TOPIC.encode(), data])
                # print(f"Published LiDAR data: {os.path.basename(filepath)} ({lidar_msg.point_num} points)")
                
        except Exception as e:
            print(f"Error publishing LiDAR data from {filepath}: {e}")
    
    def _publish_camera_data(self, filepath):
        """Read and publish camera data"""
        try:
            with open(filepath, 'rb') as f:
                cam_msg = RawImageMsg_pb2.RawImage()
                cam_msg.ParseFromString(f.read())
                
                # Serialize message
                data = cam_msg.SerializeToString()
                
                # Publish with topic
                self.cam_socket.send_multipart([CAM_TOPIC.encode(), data])
                # print(f"Published camera data: {os.path.basename(filepath)}") 
        except Exception as e:
            print(f"Error publishing camera data from {filepath}: {e}")

    def publish_data(self, real_time=False, rate_multiplier=1.0, gnss_fake_after_seconds=None):
        """Publish all data files in chronological order"""
        if not self.data_files:
            print("No data files to publish")
            return
        
        start_time = time.time()
        first_timestamp = self.data_files[0].timestamp

        print(f"Starting data publishing...")
        print(f"Real-time mode: {real_time}")
        print(f"Rate multiplier: {rate_multiplier}")
        
        for i, data_file in enumerate(tqdm(self.data_files)):
            elapsed_data_time = data_file.timestamp - first_timestamp
            # Calculate timing for real-time playback
            if real_time and i > 0:
                target_time = start_time + (elapsed_data_time / rate_multiplier)
                current_time = time.time()
                
                if current_time < target_time:
                    sleep_time = target_time - current_time
                    time.sleep(sleep_time)
            
            # Publish based on sensor type
            if data_file.sensor_type == "gnss":
                self._publish_gnss_data(data_file.filepath, gnss_fake_after_seconds > 0 and elapsed_data_time >= gnss_fake_after_seconds)
            elif data_file.sensor_type == "imu":
                self._publish_imu_data(data_file.filepath)
            elif data_file.sensor_type == "lidar":
                self._publish_lidar_data(data_file.filepath)
            elif data_file.sensor_type == "camera":
                self._publish_camera_data(data_file.filepath)
            
            # Small delay between messages if not in real-time mode
            if not real_time:
                time.sleep(0.01)  # 10ms delay
        
        print("Data publishing completed")
    
    def close(self):
        """Close ZMQ sockets and context"""
        self.lidar_socket.close()
        self.imu_socket.close()
        self.gnss_socket.close()
        self.cam_socket.close()
        self.context.term()
        print("ZMQ Publisher closed")

def main():
    import argparse
    
    parser = argparse.ArgumentParser(description='ZMQ Publisher for sensor data')
    parser.add_argument('--data-dir', 
                       default='A13/data/data_2025-08-01-11-14-42',
                       help='Path to data directory')
    parser.add_argument('--real-time', action='store_true',
                       help='Publish data in real-time based on timestamps')
    parser.add_argument('--rate', type=float, default=1.0,
                       help='Rate multiplier for playback speed (1.0 = normal speed)')
    parser.add_argument('--gnss-fake-after', type=float, default='-1',
                       help='Fake GNSS messages after specified seconds')
    
    args = parser.parse_args()
    
    if not os.path.exists(args.data_dir):
        print(f"Error: Data directory does not exist: {args.data_dir}")
        return 1
    
    publisher = ZMQPublisher(args.data_dir)
    
    try:
        publisher.publish_data(real_time=args.real_time, rate_multiplier=args.rate, 
                             gnss_fake_after_seconds=args.gnss_fake_after)
    except KeyboardInterrupt:
        print("\nInterrupted by user")
    finally:
        publisher.close()
    
    return 0

if __name__ == "__main__":
    sys.exit(main())
