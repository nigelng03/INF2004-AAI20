@echo off
rem Start the MQTT broker for the car. The laptop must be on the same 2.4 GHz hotspot as
rem the car, at the IP written in wifi_secrets.h (MQTT_BROKER_IP). Windows only; on
rem macOS/Linux run:  amqtt -c tools/broker.yaml
rem Install once:  python -m pip install --user amqtt paho-mqtt pyserial
rem Then, in another window:  python tools\decode_frames.py live 127.0.0.1
cd /d "%~dp0"
rem pip --user installs (python.org Python): %APPDATA%\Python\Python3xx\Scripts
for /d %%P in ("%APPDATA%\Python\Python3*") do (
    if exist "%%P\Scripts\amqtt.exe" (
        "%%P\Scripts\amqtt.exe" -c broker.yaml
        goto :done
    )
)
rem Microsoft Store Python:
for /d %%P in ("%LOCALAPPDATA%\Packages\PythonSoftwareFoundation.Python.3.13_*") do (
    if exist "%%P\LocalCache\local-packages\Python313\Scripts\amqtt.exe" (
        "%%P\LocalCache\local-packages\Python313\Scripts\amqtt.exe" -c broker.yaml
        goto :done
    )
)
echo amqtt not found - install it with:  python -m pip install --user amqtt paho-mqtt
:done
pause
