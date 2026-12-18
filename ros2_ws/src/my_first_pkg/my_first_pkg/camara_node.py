#!/usr/bin/env python3
"""
hole_detector_node.py
----------------------
Nodo ROS2 que abre la camara, corre la deteccion de huecos (marco verde +
filtros de brillo/area/circularidad + memoria anti-parpadeo) y publica las
coordenadas de los huecos confirmados en /detected_holes (geometry_msgs/PoseArray),
en METROS, relativos a la esquina superior-izquierda del ROI verde.

Tambien publica la imagen anotada en /hole_detection/image_annotated para
verla en rqt_image_view (util si no tienes entorno grafico / cv2.imshow falla).
"""

import cv2
import numpy as np
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseArray, Pose
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


# ── PARAMETROS DE DETECCION (idénticos a tu script original) ─────────
BAJO_VERDE = np.array([60,  40,  150])
ALTO_VERDE = np.array([80, 125, 255])

KERNEL      = np.ones((3, 3), np.uint8)
KERNEL_BIG  = np.ones((3, 3), np.uint8)
KERNEL_HOLE = np.ones((2, 2), np.uint8)

RATIO_BRILLO_MIN = 0.10
RATIO_BRILLO_MAX = 0.40
RATIO_AREA_MIN   = 0.0002
RATIO_AREA_MAX   = 0.003
CIRC_MIN         = 0.66

FRAMES_MEMORIA   = 9
FRAMES_CONFIRMAR = 2
DISTANCIA_MATCH  = 12

FRAMES_CALIBRACION = 30
TOLERANCIA_ROI     = 0.15


def brillo_medio(hsv_roi, contorno):
    mascara = np.zeros(hsv_roi.shape[:2], dtype=np.uint8)
    cv2.drawContours(mascara, [contorno], -1, 255, -1)
    canal_V = hsv_roi[:, :, 2]
    pixeles = canal_V[mascara == 255]
    if len(pixeles) == 0:
        return 0
    return float(np.mean(pixeles))


def huecos_confirmados(huecos_actuales, historial):
    confirmados = []
    for h in huecos_actuales:
        cx, cy = h[0], h[1]
        apariciones = 0
        for frame_anterior in historial:
            for (px, py) in frame_anterior:
                if abs(px - cx) < DISTANCIA_MATCH and abs(py - cy) < DISTANCIA_MATCH:
                    apariciones += 1
                    break
        if apariciones >= FRAMES_CONFIRMAR - 1:
            confirmados.append(h)
    return confirmados


class HoleDetectorNode(Node):
    def __init__(self):
        super().__init__('hole_detector_node')

        # ── Parametros configurables desde launch/CLI ─────────────
        self.declare_parameter('camera_index', 1)
        self.declare_parameter('ancho_placa_cm', 10.0)
        self.declare_parameter('alto_placa_cm', 7.0)
        self.declare_parameter('show_gui', True)          # cv2.imshow local
        self.declare_parameter('publish_image', True)      # topico de imagen anotada
        self.declare_parameter('frame_rate_hz', 30.0)
        self.declare_parameter('frame_id', 'pcb_plate')

        cam_index   = self.get_parameter('camera_index').value
        self.ancho_mm = self.get_parameter('ancho_placa_cm').value * 10.0
        self.alto_mm  = self.get_parameter('alto_placa_cm').value * 10.0
        self.show_gui = self.get_parameter('show_gui').value
        self.publish_image = self.get_parameter('publish_image').value
        rate_hz     = self.get_parameter('frame_rate_hz').value
        self.frame_id = self.get_parameter('frame_id').value

        # ── Camara ─────────────────────────────────────────────────
        self.cap = cv2.VideoCapture(cam_index)
        if not self.cap.isOpened():
            self.get_logger().error('No se pudo abrir la camara!')
            raise RuntimeError('No se pudo abrir la camara')
        self.get_logger().info('Camara abierta correctamente.')

        # ── Estado de calibracion robusta del ROI ─────────────────
        self.w_calibrado = None
        self.h_calibrado = None
        self.buffer_calibracion = deque(maxlen=FRAMES_CALIBRACION)
        self.historial_huecos = deque(maxlen=FRAMES_MEMORIA)

        # ── Publishers ─────────────────────────────────────────────
        self.pub_holes = self.create_publisher(PoseArray, '/detected_holes', 10)
        self.bridge = CvBridge()
        if self.publish_image:
            self.pub_image = self.create_publisher(Image, '/hole_detection/image_annotated', 5)

        # ── Timer principal (reemplaza el while True del script original) ─
        self.timer = self.create_timer(1.0 / rate_hz, self.procesar_frame)

        self.get_logger().info('=== hole_detector_node listo, publicando en /detected_holes ===')

    # ------------------------------------------------------------------
    def procesar_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('No se recibio frame de la camara')
            return

        frame_blur = cv2.GaussianBlur(frame, (5, 5), 2)
        frame_HSV  = cv2.cvtColor(frame_blur, cv2.COLOR_BGR2HSV)

        # ── PASO 1: Detectar area verde (ROI) ─────────────────────
        mascara_verde = cv2.inRange(frame_HSV, BAJO_VERDE, ALTO_VERDE)
        mascara_verde = cv2.morphologyEx(mascara_verde, cv2.MORPH_CLOSE, KERNEL_BIG)

        contornos, _ = cv2.findContours(mascara_verde, cv2.RETR_EXTERNAL,
                                         cv2.CHAIN_APPROX_SIMPLE)
        if not contornos:
            cv2.putText(frame, "Area verde no encontrada", (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 0, 255), 2)
            self._publish_holes([])
            self._show_or_publish(frame)
            return

        c_verde = max(contornos, key=cv2.contourArea)
        if cv2.contourArea(c_verde) < 5000:
            self._publish_holes([])
            self._show_or_publish(frame)
            return

        c_verde_hull = cv2.convexHull(c_verde)
        x, y, w, h = cv2.boundingRect(c_verde_hull)
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)

        area_roi = cv2.contourArea(c_verde_hull)
        if area_roi <= 0:
            area_roi = w * h

        # ── Calibracion robusta de w,h ─────────────────────────────
        if self.w_calibrado is None:
            self.buffer_calibracion.append((w, h))
            if len(self.buffer_calibracion) == self.buffer_calibracion.maxlen:
                ws = [wh[0] for wh in self.buffer_calibracion]
                hs = [wh[1] for wh in self.buffer_calibracion]
                self.w_calibrado = float(np.median(ws))
                self.h_calibrado = float(np.median(hs))
                self.get_logger().info(
                    f'Calibracion ROI lista: W={self.w_calibrado:.1f} H={self.h_calibrado:.1f}')
            w_ref, h_ref = w, h
            cv2.putText(frame, f"Calibrando... {len(self.buffer_calibracion)}/{FRAMES_CALIBRACION}",
                        (20, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
        else:
            w_ref, h_ref = self.w_calibrado, self.h_calibrado
            desvio_w = abs(w - w_ref) / w_ref
            desvio_h = abs(h - h_ref) / h_ref
            if desvio_w > TOLERANCIA_ROI or desvio_h > TOLERANCIA_ROI:
                cv2.putText(frame, "ROI ANOMALO (revisar luz/obstruccion)",
                            (20, 110), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                self.get_logger().warn(
                    f'ROI anomalo w={w}(ref {w_ref:.0f}) h={h}(ref {h_ref:.0f})')

        mm_por_px_x = self.ancho_mm / w_ref
        mm_por_px_y = self.alto_mm / h_ref

        # ── PASO 2: Preparar ROI ────────────────────────────────────
        roi      = frame[y:y + h, x:x + w]
        roi_norm = cv2.normalize(roi, None, 0, 255, cv2.NORM_MINMAX)
        roi_blur = cv2.GaussianBlur(roi_norm, (3, 3), 1)
        roi_HSV  = cv2.cvtColor(roi_blur, cv2.COLOR_BGR2HSV)

        verde_mask   = cv2.inRange(roi_HSV, BAJO_VERDE, ALTO_VERDE)
        pixels_verde = roi_HSV[:, :, 2][verde_mask == 255]
        brillo_verde = float(np.mean(pixels_verde)) if len(pixels_verde) > 0 else 128

        # ── PASO 3: Mascara de huecos ────────────────────────────────
        mascara_roi = cv2.inRange(roi_HSV, BAJO_VERDE, ALTO_VERDE)
        mascara_roi = cv2.dilate(mascara_roi, KERNEL, iterations=1)

        mascara_huecos = cv2.bitwise_not(mascara_roi)
        mascara_huecos = cv2.morphologyEx(mascara_huecos, cv2.MORPH_OPEN, KERNEL_HOLE)

        contornos_b, _ = cv2.findContours(mascara_huecos, cv2.RETR_CCOMP,
                                           cv2.CHAIN_APPROX_SIMPLE)
        huecos_crudos = []

        for contorno in contornos_b:
            area = cv2.contourArea(contorno)
            if area < 1:
                continue
            hull = cv2.convexHull(contorno)
            area_hull = cv2.contourArea(hull)
            peri_hull = cv2.arcLength(hull, True)
            if peri_hull == 0:
                continue

            circ = 4 * np.pi * area_hull / (peri_hull ** 2)
            ratio_area = area / area_roi

            if ratio_area < RATIO_AREA_MIN or ratio_area > RATIO_AREA_MAX:
                continue
            if circ < CIRC_MIN or circ > 1.00:
                continue

            b = brillo_medio(roi_HSV, hull)
            if area < 20:
                M_tmp = cv2.moments(hull)
                if M_tmp["m00"] != 0:
                    cy_c = min(int(M_tmp["m01"] / M_tmp["m00"]), roi_HSV.shape[0] - 1)
                    cx_c = min(int(M_tmp["m10"] / M_tmp["m00"]), roi_HSV.shape[1] - 1)
                    b = float(roi_HSV[cy_c, cx_c, 2])

            ratio = b / brillo_verde if brillo_verde > 0 else 0
            if ratio < RATIO_BRILLO_MIN or ratio > RATIO_BRILLO_MAX:
                continue

            M = cv2.moments(hull)
            if M["m00"] == 0:
                continue

            cx_roi = int(M["m10"] / M["m00"])
            cy_roi = int(M["m01"] / M["m00"])
            cx_real = cx_roi + x
            cy_real = cy_roi + y

            x_mm = cx_roi * mm_por_px_x
            y_mm = cy_roi * mm_por_px_y

            huecos_crudos.append((cx_real, cy_real, b, area, circ, ratio, x_mm, y_mm))

        # ── PASO 4: Memoria temporal anti-parpadeo ────────────────────
        posiciones_actuales = [(hu[0], hu[1]) for hu in huecos_crudos]
        huecos = huecos_confirmados(huecos_crudos, self.historial_huecos)
        self.historial_huecos.append(posiciones_actuales)

        for i, hu in enumerate(huecos):
            cx_real, cy_real, b, area, circ, ratio, x_mm, y_mm = hu
            cv2.circle(frame, (cx_real, cy_real), 5, (255, 0, 0), -1)
            cv2.circle(frame, (cx_real, cy_real), 8, (255, 255, 255), 2)
            cv2.putText(frame, f"#{i+1} ({x_mm:.0f},{y_mm:.0f})mm",
                        (cx_real - 6, cy_real - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 2)

        if huecos:
            posiciones_h = "  ".join(
                [f"#{i+1}({hu[6]:.1f},{hu[7]:.1f})mm" for i, hu in enumerate(huecos)])
            cv2.putText(frame, f"HUECOS ({len(huecos)}): {posiciones_h}",
                        (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 215, 255), 2)
        else:
            cv2.putText(frame, "Hueco no encontrado",
                        (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 215, 255), 2)

        self._publish_holes(huecos)
        self._show_or_publish(frame, mascara_huecos)

    # ------------------------------------------------------------------
    def _publish_holes(self, huecos):
        """Publica los huecos confirmados como PoseArray, en METROS,
        relativos a la esquina superior-izquierda del ROI verde."""
        msg = PoseArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id

        for hu in huecos:
            _, _, _, _, _, _, x_mm, y_mm = hu
            pose = Pose()
            pose.position.x = x_mm / 1000.0
            pose.position.y = y_mm / 1000.0
            pose.position.z = 0.0
            pose.orientation.w = 1.0  # sin rotacion
            msg.poses.append(pose)

        self.pub_holes.publish(msg)

    def _show_or_publish(self, frame, mascara_huecos=None):
        if self.show_gui:
            cv2.imshow("Ventana", frame)
            if mascara_huecos is not None:
                cv2.imshow("Bordes huecos", mascara_huecos)
            cv2.waitKey(1)

        if self.publish_image:
            img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = self.frame_id
            self.pub_image.publish(img_msg)

    def destroy_node(self):
        self.cap.release()
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HoleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
