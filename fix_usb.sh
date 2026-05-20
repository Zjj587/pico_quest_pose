#!/bin/bash
echo "写入 udev 规则..."
printf '%s\n' 'SUBSYSTEM=="usb", ATTR{idVendor}=="2833", MODE="0666", GROUP="plugdev", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/51-android.rules >/dev/null
sudo chmod a+r /etc/udev/rules.d/51-android.rules

echo "重载规则..."
sudo udevadm control --reload-rules
sudo udevadm trigger

echo "重启 adb 服务..."
adb kill-server
adb start-server

echo "当前设备状态："
adb devices
