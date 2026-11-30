"""Genera los marcadores ArUco del proyecto como modelos de Gazebo.
"""
import os
import sys

import cv2
import numpy as np

DICTIONARY = cv2.aruco.DICT_4X4_50  # 4x4 bits: celdas grandes, fáciles de leer de lejos
MARKER_SIZE = 0.10                  # metros: lado del cuadro negro
MARGIN = 0.03                       # metros: margen blanco a cada lado. Debe ser
                                    # >= 20 % de MARKER_SIZE: con menos, OpenCV 4.6
                                    # (Ubuntu 24.04) confunde el borde del margen con
                                    # el del cuadro negro y no detecta el marcador
THICKNESS = 0.002                   # metros: grosor de la placa
PX_PER_BIT = 100                    # resolución de la textura

DEFAULT_IDS = [0, 1]

MODELS_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "models")

MODEL_CONFIG = """<?xml version="1.0"?>
<model>
  <name>aruco_marker_{id}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>
    Marcador ArUco DICT_4X4_50, ID {id}. Cuadro negro de {size_cm:g} cm con
    margen blanco de {margin_cm:g} cm (placa de {plate_cm:g} cm).
    Generado con scripts/generar_marcadores_aruco.py.
  </description>
</model>
"""

MODEL_SDF = """<?xml version="1.0"?>
<!-- Generado con scripts/generar_marcadores_aruco.py; no editar a mano. -->
<sdf version="1.9">
  <model name="aruco_marker_{id}">
    <static>true</static>
    <link name="link">
      <!-- Placa delgada en el plano XZ: la cara con el marcador mira hacia -Y.
           Sin colisión: es una calcomanía sobre la caja. -->
      <visual name="marcador">
        <geometry>
          <box><size>{plate:g} {thickness:g} {plate:g}</size></box>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <pbr>
            <metal>
              <albedo_map>model://aruco_marker_{id}/materials/textures/aruco_marker_{id}.png</albedo_map>
              <metalness>0</metalness>
              <roughness>1</roughness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
"""

def marker_image(marker_id):
    """Genera la imagen de marcador aruco con OpenCV"""
    dictionary = cv2.aruco.getPredefinedDictionary(DICTIONARY)
    bits = dictionary.markerSize + 2              # 4x4 de datos + borde negro de 1 bit
    marker_px = bits * PX_PER_BIT
    # OpenCV >= 4.7: generateImageMarker; OpenCV 4.6 (Ubuntu 24.04): drawMarker
    generate = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    marker = generate(dictionary, marker_id, marker_px)
    margin_px = int(round(MARGIN / MARKER_SIZE * marker_px))
    return cv2.copyMakeBorder(marker, margin_px, margin_px, margin_px, margin_px,
                              cv2.BORDER_CONSTANT, value=255)


def write_model(marker_id):
    """Representar al aruco como un modelo de Gazebo"""
    model_dir = os.path.join(MODELS_DIR, f"aruco_marker_{marker_id}")
    textures = os.path.join(model_dir, "materials", "textures")
    os.makedirs(textures, exist_ok=True)

    cv2.imwrite(os.path.join(textures, f"aruco_marker_{marker_id}.png"), marker_image(marker_id))

    plate = MARKER_SIZE + 2 * MARGIN
    fmt = dict(id=marker_id, plate=plate, thickness=THICKNESS,
               size_cm=MARKER_SIZE * 100, margin_cm=MARGIN * 100, plate_cm=plate * 100)
    with open(os.path.join(model_dir, "model.sdf"), "w") as f:
        f.write(MODEL_SDF.format(**fmt))
    with open(os.path.join(model_dir, "model.config"), "w") as f:
        f.write(MODEL_CONFIG.format(**fmt))
    return model_dir


def main():
    ids = [int(a) for a in sys.argv[1:]] or DEFAULT_IDS
    for marker_id in ids:
        print("creado", os.path.relpath(write_model(marker_id)))


if __name__ == "__main__":
    main()
