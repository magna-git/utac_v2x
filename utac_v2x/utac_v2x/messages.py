import json
import time


class MessageFactory:
    """Fabrique les CAM / CPM / DENM d'UNE station (un véhicule)."""

    def __init__(self, station_id, encoding='json'):
        if encoding not in ('json',):                 # 'cdr' ajouté plus tard
            raise ValueError(f'encodage inconnu : {encoding}')
        self.station = station_id
        self.encoding = encoding
        self.seq = {'CAM': 0, 'CPM': 0, 'DENM': 0}   # un compteur par type

    def _build(self, kind, body):
        self.seq[kind] += 1
        msg = {'type': kind, 'station': self.station, 'seq': self.seq[kind],
               't_send': time.time(), **body}
        return encode(msg, self.encoding)

    def cam(self, lat, lon, alt, speed=None, heading=None):
        return self._build('CAM', {'lat': lat, 'lon': lon, 'alt': alt,
                                   'speed': speed, 'heading': heading})

    def cpm(self, objects, t_scan):
        return self._build('CPM', {'t_scan': t_scan, 'objects': objects})

    def denm(self, state, t_scan, dist=None, event='OBSTACLE'):
        return self._build('DENM', {'event': event, 'state': state,
                                    'dist': dist, 't_scan': t_scan})


def encode(msg, encoding='json'):
    """dict -> octets"""
    if encoding == 'json':
        return json.dumps(msg, separators=(',', ':')).encode()
    raise ValueError(encoding)


def decode(data, encoding='json'):
    """octets -> dict, ou None si le paquet est invalide"""
    if encoding == 'json':
        try:
            msg = json.loads(data)
        except ValueError:
            return None
        return msg if isinstance(msg, dict) and 'type' in msg and 'seq' in msg else None
    raise ValueError(encoding)