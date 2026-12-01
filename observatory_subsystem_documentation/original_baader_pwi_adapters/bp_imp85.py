#!/usr/bin/python3
# -*- coding: utf-8 -*-
# Copyright 2023 Baader-Planetarium GmbH

import socket
import struct
import json
from pprint import pprint


TCP_CMD_PORT = 12358
BUFFER_SIZE = 8192

USE_NETWORK_BYTE = True
DEBUG_COM = False


class Imp85():
	'''
	Baader-Planetarium Instrument Multi port 85
	Keyword arguments:
		ip 	-- ip address of IMP85 device (default="192.168.1.85")
		port 	-- dome communication port (default=12358)

	Example:
	import bp_imp85
	imp = bp_imp85.Imp85("192.168.1.85")
	imp.show_status()
	imp.set_port(1)
	imp.set_port(2)
	imp.set_port(3)
	'''
	def __init__(self, ip:str="192.168.1.85"):
		self._buffer = bytearray(BUFFER_SIZE)
		self.status_dict = {}
		self.port = TCP_CMD_PORT
		self.sock = None
		self._status_dict={}

		try:
			# Check if valid IP adress
			_ = socket.inet_aton(ip)
			self.ip = ip
		except Exception as e:
			print(f'"{ip}" is not a valid IP address: {e}')

		return

	def reboot(self):
		'''Reboot the dome controller (takes ~30s)'''
		req = {'req': 'reboot'}
		return self._send_dict(req)

	def get_status(self):
		'''Get the dome status dictionary (-> MyDome.status_dict)'''
		req = {'cmd': 'status'}
		rep = self._send_dict(req)
		if rep is not None:
			self._status_dict = rep.get('status')
			return True
		return False

	def show_status(self):
		'''print the dome status dictionary'''
		self.get_status()
		pprint(self._status_dict)
		return

	def set_port(self, port_nb:int):
		'''Stop all drives. This can be issued at any time and will also work even if the dome is set to MANUAL mode (it will not LOCK the drives)'''
		if (port_nb in [1,2,3]):
			port_str = f'set_port{port_nb}'
			req = {'cmd': port_str}
			return self._is_ack(self._send_dict(req))
		else:
			print("ERROR, port number must be 1,2 or 3!")
			return False

	def _is_ack(self, reply_dict:dict):
		if reply_dict is None:
			return False
		else:
			ack = reply_dict.get('rep')
			if ack == 'ACK':
				return True
			else:
				err = reply_dict.get('err')
				if err:
					print(f'ERROR: {err}')
				return False


	def _pack_dict(self, data_dict: dict)->bytes:
		"""Pack python dict to JSON (utf-8 encoding and append to 4 bytes message length)"""
		data_json = json.dumps(data_dict).encode('utf-8')
		return struct.pack('!I', len(data_json)) + data_json

	def _send_dict(self, request:dict):
		buffer = b''
		reply_dict = None
		self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
		self.sock.settimeout(10.0)
		self.sock.connect((self.ip, self.port))

		# [4 bytes message length (!I)][message]

		if USE_NETWORK_BYTE:
			data_to_be_send = self._pack_dict(request)
		else:
			data_to_be_send = json.dumps(request).encode('utf-8')

		if DEBUG_COM:
			print(f'Send: {data_to_be_send}')

		self.sock.sendall(self._pack_dict(request))
		# Get length of message:

		if USE_NETWORK_BYTE:
			buffer = self.sock.recv(BUFFER_SIZE)
			if len(buffer) >= 4:
				size = struct.unpack('!I', buffer[:4])[0]

				while len(buffer) < (size + 4):
					chunk = self.sock.recv((size + 4) - len(buffer))
					if not chunk:
						break
					buffer += chunk
		else:
			while True:
				chunk = self.sock.recv(BUFFER_SIZE-len(buffer))
				if not chunk:
					break
				else:
					buffer += chunk

		self.sock.shutdown(socket.SHUT_RDWR) # By convention, but not actually necessary
		self.sock.close()

		if DEBUG_COM is True:
			print(f'Recv: "{buffer}"')

		if buffer:
			try:
				if USE_NETWORK_BYTE:
					reply_dict = json.loads(buffer[4:])
				else:
					reply_dict = json.loads(buffer)
			except json.JSONDecodeError as e:
				print(f'Error parsing response "{buffer}": {e}')

		else:
			print('ERROR: No response!')

		return reply_dict
