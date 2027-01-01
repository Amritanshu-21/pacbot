"""Boilerplate for PB Task 1B.

Subscribes to the simulator's sensor topic, logs each reading, and publishes
a wheel velocity command back. Fill in your control logic where marked.

Run (three terminals):
    mosquitto
    ./task_1b_launch
    python3 task_1b_boilerplate.py
"""
import json

import paho.mqtt.client as mqtt

MQTT_HOST = "localhost"
MQTT_PORT = 1883
TOPIC_SENSORS = "pacbot/sensors"      # simulator publishes, this file subscribes
TOPIC_WHEEL_VEL = "pacbot/wheel_vel"  # this file publishes, simulator subscribes


def _mqtt_client():
    # paho-mqtt >= 2.0 requires picking a callback API version explicitly.
    try:
        return mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
    except AttributeError:
        return mqtt.Client()


def on_message(client, userdata, msg):
    data = json.loads(msg.payload.decode())

    fl = data["sl"]            # left_front_reading  = data["sl"]
    fr = data["sr"]            # right_front_reading = data["sr"]
    sl = data["fl"]            # left_side_reading   = data["fl"]
    sr = data["fr"]            # Side-right ToF distance readings 
    yaw_rate = data["gyro"][2]  # rad/s about z
    dt = data["dt"]            # s, simulator timestep

    print(f"fl={fl:.3f} fr={fr:.3f} sl={sl:.3f} sr={sr:.3f} "
          f"yaw_rate={yaw_rate:+.3f} dt={dt:.4f}")
          
    try:
        client.turning
    except AttributeError:
        client.turning=False
        client.turn_angle=0.0
        client.turn_direction=0
        client.turn_target=1.45
        client.integral=0.0
        client.prev_err=0.0
        client.settling=False
        client.settle_time=0.0
    fixed_dst=0.20
    frontblock=fl<0.18 and fr<0.18
    front_open=fl>0.25 and fr>0.25
    left_open=sl>0.20
    right_open=sr>0.30
    kp=6.0
    ki=0.03
    kd=0.12
    #print(
    #f"FB={frontblock} LO={left_open} RO={right_open} "
    #f"TURN={client.turning} DIR={client.turn_direction}")
    feedback=0.0
    if client.turning:
        if not client.settling: 
            client.turn_angle +=abs(yaw_rate)*dt
            if client.turn_direction==1:
                left_vel=12.0
                right_vel=1.5
            else:
                left_vel=1.5
                right_vel=12.0
            if client.turn_angle>=0.8 and front_open:
                    client.settling=True
                    client.settle_time=0.0
                    left_vel=0.0
                    right_vel=0.0
        else: 
            left_vel=0.0
            right_vel=0.0
            if abs(yaw_rate)<0.35: client.settle_time += dt
            else: client.settle_time=0.0
            if client.settle_time>=0.10:
                client.turning=False
                client.settling=False
                client.turn_angle=0.0
                client.integral=0.0
                client.prev_err=fixed_dst-sl
    else:
        if left_open and frontblock:
            client.turning=True
            client.turn_direction=-1
            client.turn_angle=0.0
            client.turn_target=1.45
            client.settling=False
            client.settle_time=0.0
            left_vel=1.5
            right_vel=12.0
        elif frontblock:
            if right_open:
                client.turning=True
                client.turn_direction=1
                client.turn_angle=0.0
                client.turn_target=1.45
                client.settling=False
                client.settle_time=0.0
                left_vel=12.0
                right_vel=1.5
            else:
                client.turning=True
                client.turn_direction=1
                client.turn_angle=0.0
                client.turn_target=3.14
                client.settling=False
                client.settle_time=0.0
                left_vel=12.0
                right_vel=1.5
        else:
            left_wall=sl<0.50
            right_wall=sr<0.50
            if left_wall and right_wall:
                error=10*(sr-sl)
            elif left_wall: error=fixed_dst-sl
            elif right_wall: error=sr-fixed_dst
            else: error=0.0
            if abs(error)<0.015: error=0.0
            client.integral += error*dt
            derivative=(error-client.prev_err)/dt
            p=kp*error
            i=ki*client.integral
            d=kd*derivative
            feedback=p+i+d-0.15*yaw_rate
            if feedback>3.0: feedback=3.0
            elif feedback<-3.0: feedback=-3.0
            client.prev_err=error
            if frontblock and not client.turning: speed=6.0
            else: speed=12.0
            left_vel=speed+feedback
            right_vel=speed-feedback
            #print(f"sl={sl:.3f} error={error:.3f} feedback={feedback:.3f} L={left_vel:.2f} R={right_vel:.2f}")
            if left_vel>15.0: left_vel=15.0
            if right_vel>15.0: right_vel=15.0
            if left_vel<3.5: left_vel=3.5
            if right_vel<3.5: right_vel=3.5
    print(
    f"TURN={client.turning} SETTLE={client.settling} "
    f"ANGLE={client.turn_angle:.2f} "
    f"SETTLE_TIME={client.settle_time:.3f} "
    f"YAW={yaw_rate:+.3f}"
)
    client.publish(TOPIC_WHEEL_VEL, json.dumps({
        "left": float(left_vel), "right": float(right_vel),
    }))


def main():
    client = _mqtt_client()
    client.on_message = on_message
    client.connect(MQTT_HOST, MQTT_PORT)
    client.subscribe(TOPIC_SENSORS)
    client.loop_forever()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
