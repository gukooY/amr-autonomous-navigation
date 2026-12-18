#!/usr/bin/env python3
"""check_yaw.py - cap_bot 회전 테스트용 yaw 확인 스크립트"""
import subprocess, math, re

CURRENT_WHEEL_BASE = 0.3643  # 현재 params.yaml 값

result = subprocess.run(
    ['ros2', 'topic', 'echo', '/odom', '--once', '--field', 'pose.pose.orientation'],
    capture_output=True, text=True, timeout=10
)
output = result.stdout
z = float(re.search(r'z:\s*([-\d.e]+)', output).group(1))
w = float(re.search(r'w:\s*([-\d.e]+)', output).group(1))

yaw_deg = math.degrees(2 * math.atan2(z, w))
print(f"현재 yaw: {yaw_deg:.2f}°")

remainder = yaw_deg % 360
if remainder > 180:
    remainder -= 360
print(f"360° 대비 오차: {remainder:.2f}°")

if abs(remainder) < 2:
    print("✅ wheel_base 양호")
else:
    ratio = yaw_deg / 360.0
    new_wb = CURRENT_WHEEL_BASE * ratio
    print(f"{'⚠️' if abs(remainder) < 5 else '❌'} 보정 필요")
    print(f"→ 새 wheel_base 추정: {new_wb:.4f}m (현재: {CURRENT_WHEEL_BASE}m)")