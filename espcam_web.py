from ultralytics import YOLO
import cv2
import time
import numpy as np
import requests
import threading
from flask import Flask, Response, jsonify
import paho.mqtt.client as mqtt
import os
import json
import socket
import subprocess
import re
from dataclasses import dataclass
from typing import List, Dict, Optional, Tuple

ESP_URL = os.getenv('ESP_URL', 'auto')
MODEL_PATH = 'yolov8n-pose.pt'

# Estado compartilhado
latest_frame_lock = threading.Lock()
latest_frame_jpeg = None

# Carrega modelo
model = YOLO(MODEL_PATH)

# Descoberta automática do IP da ESP32-CAM
CURRENT_ESP_URL = None  # será definido por descoberta quando ESP_URL == 'auto'

def _get_local_prefix() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('8.8.8.8', 80))
        ip = s.getsockname()[0]
        s.close()
        parts = ip.split('.')
        return '.'.join(parts[:3]) + '.'
    except Exception:
        return '192.168.0.'

def _list_arp_ips() -> list:
    ips = []
    try:
        out = subprocess.check_output(['arp', '-a'], text=True, timeout=2)
        for m in re.finditer(r'\((\d+\.\d+\.\d+\.\d+)\)', out):
            ips.append(m.group(1))
    except Exception:
        pass
    # Garante prefixo local como prioridade
    prefix = _get_local_prefix()
    ips = [ip for ip in ips if ip.startswith(prefix)]
    return list(dict.fromkeys(ips))  # únicos, preserva ordem

def discover_esp_url(timeout: float = 1.5) -> Optional[str]:
    # 1) Se variável definida e responder, usa
    if ESP_URL and ESP_URL != 'auto':
        try:
            r = requests.get(ESP_URL, timeout=timeout)
            if r.status_code == 200:
                return ESP_URL.rstrip('/') + '/'
        except Exception:
            pass
    # 2) Tenta alvos do ARP
    candidates = _list_arp_ips()
    for ip in candidates:
        base = f'http://{ip}/'
        try:
            r = requests.get(base, timeout=timeout)
            if r.status_code == 200:
                txt = (r.text or '')[:2048]
                if 'ESP32' in txt or 'ESP' in txt or 'Camera' in txt:
                    return base
                # Snapshot confirma câmera
                try:
                    rs = requests.get(base + 'capture', timeout=timeout)
                    if rs.status_code == 200 and rs.content.startswith(b'\xff\xd8'):
                        return base
                except Exception:
                    pass
            # Tenta endpoints de stream diretos
            for path in ['stream', '?action=stream']:
                try:
                    rr = requests.get(base + path, stream=True, timeout=timeout)
                    if rr.status_code == 200 and 'multipart/x-mixed-replace' in rr.headers.get('Content-Type', ''):
                        return base
                except Exception:
                    pass
        except Exception:
            continue
    return None

# Configuração dinâmica (carregada do JSON, com defaults)
def _get_default_config():
	return {
		"camera_settings": {
			"frame_width": 320,
			"frame_height": 240,
			"min_confidence": 0.4,
			"interaction_threshold": 0.5,
			"frame_skip": 3
		},
		"logic_settings": {
			"cooldown_seconds": 1.5
		},
		"smoothing_settings": {
			"enabled": True,
			"alpha": 0.6
		},
		"product_zones": [
			{"id": 1, "name": "Produto A", "x": 40, "y": 60, "width": 90, "height": 70, "min_interaction_time": 1.0, "max_interaction_time": 8.0, "sensitivity": 0.35, "price": 0.0},
			{"id": 2, "name": "Produto B", "x": 150, "y": 60, "width": 90, "height": 70, "min_interaction_time": 1.0, "max_interaction_time": 8.0, "sensitivity": 0.35, "price": 0.0}
		],
		"detection_settings": {
			"arm_keypoints": [7, 8, 9, 10],
			"hand_keypoints": [9, 10],
			"use_hand_only": True,
			"require_both_hands": False
		}
	}

def _load_config(config_file: str) -> dict:
	try:
		if os.path.exists(config_file):
			with open(config_file, 'r', encoding='utf-8') as f:
				return json.load(f)
		return _get_default_config()
	except Exception:
		return _get_default_config()

config = _load_config('product_zones_config.json')

FRAME_WIDTH = config['camera_settings']['frame_width']
FRAME_HEIGHT = config['camera_settings']['frame_height']
MIN_CONF = config['camera_settings']['min_confidence']
INTERACTION_THRESHOLD = config['camera_settings']['interaction_threshold']
FRAME_SKIP = config['camera_settings']['frame_skip']

ARM_KEYPOINTS = config['detection_settings']['arm_keypoints']
HAND_KEYPOINTS = config['detection_settings']['hand_keypoints']
USE_HAND_ONLY = config['detection_settings']['use_hand_only']
REQUIRE_BOTH_HANDS = config['detection_settings']['require_both_hands']

COOLDOWN_SECONDS = config.get('logic_settings', {}).get('cooldown_seconds', 1.5)
SMOOTHING_ENABLED = config.get('smoothing_settings', {}).get('enabled', True)
SMOOTHING_ALPHA = config.get('smoothing_settings', {}).get('alpha', 0.6)

@dataclass
class ProductZone:
	id: int
	name: str
	x: int
	y: int
	width: int
	height: int
	min_interaction_time: float = 1.0
	max_interaction_time: float = 10.0
	sensitivity: float = 0.3
	price: float = 0.0

@dataclass
class Interaction:
	product_id: int
	product_name: str
	start_time: float
	end_time: Optional[float] = None
	duration: float = 0.0
	confidence: float = 0.0
	status: str = "active"
	price: float = 0.0

ZONES: List[ProductZone] = [ProductZone(**z) for z in config['product_zones']]

# Estados de interação e suavização
active_interactions: Dict[int, Interaction] = {}
completed_interactions: List[Interaction] = []
cooldown_until: Dict[int, float] = {}
_smoothed_keypoints = None
_smoothed_conf = None

def _point_in_zone(point: Tuple[int, int], zone: ProductZone) -> bool:
	x, y = point
	return (zone.x <= x <= zone.x + zone.width and zone.y <= y <= zone.y + zone.height)

def _calculate_zone_interaction(keypoints, confidences, zone: ProductZone) -> Tuple[bool, float]:
	points_in_zone = 0
	total_conf = 0.0
	valid_points = 0
	keypoints_to_check = HAND_KEYPOINTS if USE_HAND_ONLY else ARM_KEYPOINTS
	for i in keypoints_to_check:
		try:
			if confidences[i] > MIN_CONF:
				x, y = int(keypoints[i][0]), int(keypoints[i][1])
				if _point_in_zone((x, y), zone):
					points_in_zone += 1
					total_conf += float(confidences[i])
					valid_points += 1
		except Exception:
			continue
	if valid_points == 0:
		return False, 0.0
	interaction_ratio = points_in_zone / valid_points
	avg_conf = total_conf / valid_points
	if REQUIRE_BOTH_HANDS and len(keypoints_to_check) == 2:
		both_hands = points_in_zone == 2
		is_interacting = (both_hands and avg_conf >= zone.sensitivity)
	else:
		is_interacting = (interaction_ratio >= INTERACTION_THRESHOLD and avg_conf >= zone.sensitivity)
	return is_interacting, avg_conf

def _update_interactions(frame_time: float, keypoints, confidences):
	for zone in ZONES:
		zone_id = zone.id
		cd = cooldown_until.get(zone_id)
		if cd is not None and frame_time < cd:
			if zone_id in active_interactions:
				del active_interactions[zone_id]
			continue
		is_interacting, confidence = _calculate_zone_interaction(keypoints, confidences, zone)
		if is_interacting:
			if zone_id not in active_interactions:
				active_interactions[zone_id] = Interaction(product_id=zone_id, product_name=zone.name, start_time=frame_time, confidence=confidence, price=zone.price)
			else:
				ia = active_interactions[zone_id]
				ia.duration = frame_time - ia.start_time
				ia.confidence = max(ia.confidence, confidence)
		else:
			if zone_id in active_interactions:
				ia = active_interactions[zone_id]
				ia.end_time = frame_time
				ia.duration = frame_time - ia.start_time
				if ia.duration >= zone.min_interaction_time and ia.duration <= zone.max_interaction_time:
					ia.status = 'completed'
					completed_interactions.append(ia)
				else:
					ia.status = 'invalid'
				del active_interactions[zone_id]
				cooldown_until[zone_id] = frame_time + COOLDOWN_SECONDS

def _draw_zones(frame: np.ndarray) -> np.ndarray:
	for zone in ZONES:
		if zone.id in active_interactions:
			color = (0, 0, 255)
			thickness = 3
		else:
			color = (0, 255, 0)
			thickness = 2
		cv2.rectangle(frame, (zone.x, zone.y), (zone.x + zone.width, zone.y + zone.height), color, thickness)
		label = f"{zone.name} - R$ {zone.price:.2f}"
		size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)[0]
		cv2.rectangle(frame, (zone.x, zone.y - 25), (zone.x + size[0] + 5, zone.y - 5), color, -1)
		cv2.putText(frame, label, (zone.x + 2, zone.y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
	return frame

def _draw_interactions_info(frame: np.ndarray) -> np.ndarray:
	y = 30
	font = cv2.FONT_HERSHEY_SIMPLEX
	cv2.rectangle(frame, (5, 5), (300, 120), (0, 0, 0), -1)
	cv2.rectangle(frame, (5, 5), (300, 120), (255, 255, 255), 1)
	if active_interactions:
		cv2.putText(frame, "INTERAÇÕES ATIVAS:", (10, y), font, 0.6, (0, 255, 255), 1)
		y += 20
		for ia in active_interactions.values():
			text = f"• {ia.product_name} - {ia.duration:.1f}s"
			cv2.putText(frame, text, (10, y), font, 0.6, (255, 255, 255), 1)
			y += 20
	else:
		cv2.putText(frame, "Nenhuma interação ativa", (10, y), font, 0.6, (128, 128, 128), 1)
		y += 20
	text = f"Total vendas: {len(completed_interactions)}"
	cv2.putText(frame, text, (10, y), font, 0.6, (0, 255, 0), 1)
	return frame


def _iter_jpeg_stream(response):
	"""Itera frames JPEG a partir de uma resposta HTTP com MJPEG."""
	byte_data = bytes()
	for chunk in response.iter_content(chunk_size=1024):
		byte_data += chunk
		start_index = byte_data.find(b'\xff\xd8')
		end_index = byte_data.find(b'\xff\xd9')
		if start_index != -1 and end_index != -1:
			jpg_data = byte_data[start_index:end_index + 2]
			byte_data = byte_data[end_index + 2:]
			yield jpg_data



def process_stream():
	global latest_frame_jpeg, _smoothed_keypoints, _smoothed_conf
	try:
		# Resolve ESP URL
		global CURRENT_ESP_URL
		if ESP_URL == 'auto' or not CURRENT_ESP_URL:
			CURRENT_ESP_URL = discover_esp_url(timeout=1.5) or CURRENT_ESP_URL
			if not CURRENT_ESP_URL:
				print('ESP32-CAM não encontrada. Tentando novamente em 3s...')
				time.sleep(3)
				return
		# Tenta endpoints de stream comuns primeiro
		candidates = [
			CURRENT_ESP_URL,
			CURRENT_ESP_URL.rstrip('/') + '/stream',
			CURRENT_ESP_URL.rstrip('/') + '/?action=stream',
		]
		for url in candidates:
			try:
				response = requests.get(url, stream=True, timeout=10)
				ctype = response.headers.get('Content-Type', '')
				if response.status_code == 200 and 'multipart/x-mixed-replace' in ctype:
					print(f"Conectado ao stream (MJPEG): {url}")
					frame_count = 0
					for jpg_data in _iter_jpeg_stream(response):
						frame = cv2.imdecode(np.frombuffer(jpg_data, np.uint8), cv2.IMREAD_COLOR)
						if frame is None:
							continue
						frame_count += 1
						if frame_count % FRAME_SKIP != 0:
							with latest_frame_lock:
								latest_frame_jpeg = jpg_data
							continue
						# Redimensiona e roda YOLO + zonas
						frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))
						results = model(frame, imgsz=FRAME_WIDTH, vid_stride=1, conf=MIN_CONF)
						for r in results:
							if r.keypoints is not None and len(r.keypoints.xy) > 0:
								keypoints_coord = r.keypoints.xy[0]
								conf = r.keypoints.conf[0]
								# smoothing
								if SMOOTHING_ENABLED:
									if _smoothed_keypoints is None:
										_smoothed_keypoints = keypoints_coord.clone()
										_smoothed_conf = conf.clone()
									else:
										_a = SMOOTHING_ALPHA
										_smoothed_keypoints = _a * keypoints_coord + (1 - _a) * _smoothed_keypoints
										_smoothed_conf = _a * conf + (1 - _a) * _smoothed_conf
									keypoints_used = _smoothed_keypoints
									conf_used = _smoothed_conf
								else:
									keypoints_used = keypoints_coord
									conf_used = conf
								_update_interactions(time.time(), keypoints_used, conf_used)
								# desenha pontos
								for i in ARM_KEYPOINTS:
									if conf_used[i] > MIN_CONF:
										x, y = int(keypoints_used[i][0]), int(keypoints_used[i][1])
										cv2.circle(frame, (x, y), 5, (0, 255, 0), -1)
						# desenha zonas e info
						frame = _draw_zones(frame)
						frame = _draw_interactions_info(frame)
						ok, enc = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
						if ok:
							with latest_frame_lock:
								latest_frame_jpeg = enc.tobytes()
					# Se o stream cair, tenta o próximo
					continue
				else:
					response.close()
			except Exception:
				pass

		# Fallback: captura periódica via endpoints de snapshot
		snapshot_endpoints = [
			CURRENT_ESP_URL.rstrip('/') + '/capture',
			CURRENT_ESP_URL.rstrip('/') + '/jpg',
			CURRENT_ESP_URL.rstrip('/') + '/photo.jpg',
			CURRENT_ESP_URL.rstrip('/') + '/snapshot',
		]
		print('Nenhum MJPEG encontrado. Usando modo snapshot periódico...')
		while True:
			for snap in snapshot_endpoints:
				try:
					r = requests.get(snap, timeout=5)
					if r.status_code == 200 and r.content.startswith(b'\xff\xd8'):
						# Processa frame
						frame = cv2.imdecode(np.frombuffer(r.content, np.uint8), cv2.IMREAD_COLOR)
						if frame is None:
							continue
						frame = cv2.resize(frame, (FRAME_WIDTH, FRAME_HEIGHT))
						results = model(frame, imgsz=FRAME_WIDTH, vid_stride=1, conf=MIN_CONF)
						for rr in results:
							if rr.keypoints is not None and len(rr.keypoints.xy) > 0:
								keypoints_coord = rr.keypoints.xy[0]
								conf = rr.keypoints.conf[0]
								# smoothing
								if SMOOTHING_ENABLED:
									if _smoothed_keypoints is None:
										_smoothed_keypoints = keypoints_coord.clone()
										_smoothed_conf = conf.clone()
									else:
										_a = SMOOTHING_ALPHA
										_smoothed_keypoints = _a * keypoints_coord + (1 - _a) * _smoothed_keypoints
										_smoothed_conf = _a * conf + (1 - _a) * _smoothed_conf
									keypoints_used = _smoothed_keypoints
									conf_used = _smoothed_conf
								else:
									keypoints_used = keypoints_coord
									conf_used = conf
								_update_interactions(time.time(), keypoints_used, conf_used)
								for i in ARM_KEYPOINTS:
									if conf_used[i] > MIN_CONF:
										x, y = int(keypoints_used[i][0]), int(keypoints_used[i][1])
										cv2.circle(frame, (x, y), 5, (0, 255, 0), -1)
						# desenha zonas e info
						frame = _draw_zones(frame)
						frame = _draw_interactions_info(frame)
						ok, enc = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
						if ok:
							with latest_frame_lock:
								latest_frame_jpeg = enc.tobytes()
						break
				except Exception:
					pass
			# Intervalo entre snapshots
			time.sleep(0.1)
	except Exception as e:
		print(f'Erro no processamento do stream: {e}')


app = Flask(__name__)


@app.get('/')
def root():
	return jsonify({
		"status": "ok",
		"endpoints": ["/processed.mjpg", "/status.json"],
		"source": ESP_URL,
		"zones": [z.__dict__ for z in ZONES]
	})


def mjpeg_generator():
	boundary = b'--frame\r\n'
	headers = b'Content-Type: image/jpeg\r\n\r\n'
	while True:
		with latest_frame_lock:
			frame = latest_frame_jpeg
		if frame is None:
			time.sleep(0.02)
			continue
		yield boundary + headers + frame + b'\r\n'


@app.get('/processed.mjpg')
def processed_stream():
	return Response(mjpeg_generator(), mimetype='multipart/x-mixed-replace; boundary=frame')


@app.get('/status.json')
def status_json():
	return jsonify({
		"active": [ia.__dict__ for ia in active_interactions.values()],
		"completed": [
			{"product_id": ia.product_id, "product_name": ia.product_name, "duration": ia.duration, "price": ia.price}
			for ia in completed_interactions
		]
	})


if __name__ == '__main__':
	# Inicia thread de processamento
	worker = threading.Thread(target=process_stream, daemon=True)
	worker.start()
	# MQTT setup
	mqtt_host = os.getenv('MQTT_HOST', '127.0.0.1')
	mqtt_port = int(os.getenv('MQTT_PORT', '1883'))
	mqtt_user = os.getenv('MQTT_USER')
	mqtt_pass = os.getenv('MQTT_PASS')
	mqtt_topic_base = os.getenv('MQTT_TOPIC_BASE', 'store/x/shelf/x')
	mqtt_client_id = os.getenv('MQTT_CLIENT_ID', 'espcam-detector')

	mqttc = mqtt.Client(client_id=mqtt_client_id, clean_session=True)
	if mqtt_user and mqtt_pass:
		mqttc.username_pw_set(mqtt_user, mqtt_pass)

	def _on_connect(client, userdata, flags, rc):
		print(f"MQTT conectado rc={rc}")

	mqttc.on_connect = _on_connect
	try:
		mqttc.connect_async(mqtt_host, mqtt_port, keepalive=30)
		mqttc.loop_start()
	except Exception as e:
		print(f"Falha ao iniciar MQTT: {e}")

	# Publisher de eventos (thread)
	def mqtt_publisher_loop():
		last_published = 0
		while True:
			# publica novas interações e limpa lista
			while completed_interactions:
				ia = completed_interactions.pop(0)
				payload = {
					"product_id": ia.product_id,
					"product_name": ia.product_name,
					"duration": ia.duration,
					"confidence": ia.confidence,
					"price": ia.price,
					"timestamp_end": ia.end_time,
				}
				topic = f"{mqtt_topic_base}/events"
				try:
					mqttc.publish(topic, json.dumps(payload), qos=1)
				except Exception as e:
					print(f"Erro publicando MQTT: {e}")
			time.sleep(0.2)

	threading.Thread(target=mqtt_publisher_loop, daemon=True).start()

	# Sobe servidor Flask
	port = int(os.getenv('PORT', '5050'))
	app.run(host='0.0.0.0', port=port, debug=False)
