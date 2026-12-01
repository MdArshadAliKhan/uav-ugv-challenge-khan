# UAV Design – Task A

## 1. Mission assumptions

- Downward-facing camera payload: 150 g.
- Total mission endurance requirement: 20 minutes.
- Mission includes a 3-minute hover-and-track phase within the total mission duration.
- Quadrotor configuration with four motors.
- Battery: 6S LiPo, nominal voltage 22.2 V.
- Usable battery capacity assumed to be 80% of rated capacity.
- Average battery current assumed to be 20 A. This is a preliminary design assumption and must be verified through testing.

## 2. Component selection

The proposed configuration is based on the Holybro X650 Development Kit, which includes the frame, flight controller, GPS, motors, ESCs, power distribution board and propellers. A 150 g downward-facing camera is added for the tracking mission.

| Component | Selected configuration |
|---|---|
| Frame | Holybro X650 V2, 650 mm carbon-fibre frame |
| Motors | 4 × T-MOTOR MN4014 KV330 |
| Propellers | Gemfan 1555 carbon-fibre propellers (included with the X650 kit) |
| ESCs | 4 × Tekko32 F4 45A ESCs |
| Battery | 6S, 10,000 mAh LiPo, minimum 15C continuous discharge rating (preliminary requirement) |
| Flight controller | Holybro Pixhawk 6C |
| Firmware | PX4 Autopilot |
| GPS | Holybro M10 GPS |
| Camera | Downward-facing camera, 150 g |

The motors, ESCs, flight controller, GPS and other electronics are treated as part of the complete development kit for the preliminary mass estimate. The exact kit bill of materials and component variants must be checked before procurement.

The selected propellers, ESC ratings, motor compatibility, mounting dimensions and electrical connections must be verified before assembly. The camera mounting hardware and any additional receiver or accessories must also be included in the final mass estimate.

## 3. Calculations

### 3.1 Total take-off mass

Estimated mass breakdown:

| Component | Estimated mass |
|---|---:|
| Holybro X650 complete development kit (without battery) | 2,000 g |
| 6S battery | 1,200 g |
| Camera | 150 g |
| Additional mounting hardware and wiring | 100 g |
| **Total** | **3,450 g** |

Total take-off mass:

m = 3.45 kg

Weight:

W = mg

W = 3.45 × 9.81 = 33.84 N

The kit and battery masses are based on the manufacturer's published specifications. The camera mass is based on the mission requirement, while the additional 100 g for mounting hardware and wiring is an estimated allowance. The final take-off mass should be confirmed by weighing the assembled aircraft.

### 3.2 Thrust-to-weight ratio

Manufacturer motor test data for the T-MOTOR MN4014 KV330 at 22.2 V, using a T-MOTOR 15 × 5CF propeller, indicates approximately 1,920 g maximum static thrust per motor.

Total maximum thrust:

T = 4 × 1.920 × 9.81

T = 75.36 N

Thrust-to-weight ratio:

TWR = Total maximum thrust / Aircraft weight

TWR = 75.36 / 33.84

TWR = 2.23

The calculated maximum thrust-to-weight ratio is approximately 2.23:1. This is an indicative estimate based on the manufacturer's static thrust test using a T-MOTOR 15 × 5CF propeller. Since the X650 kit includes Gemfan 1555 propellers, the actual maximum thrust and thrust-to-weight ratio may differ. These values should be verified using test data for the selected propellers or through controlled testing.

Required hover thrust per motor:

33.84 / 4 = 8.46 N

Equivalent thrust:

8.46 / 9.81 = 0.862 kgf

Therefore, each motor must produce approximately 862 g of thrust during hover, assuming equal thrust distribution across all four motors.

### 3.3 Endurance estimate

Battery specifications:

- Nominal voltage = 22.2 V
- Capacity = 10 Ah
- Rated energy = 22.2 × 10 = 222 Wh

Assuming 80% usable battery capacity:

Usable energy = 222 × 0.8 = 177.6 Wh

Assumed average battery current:

I = 20 A

Average power:

P = VI = 22.2 × 20 = 444 W

Estimated endurance:

Endurance = Usable energy / Average power

Endurance = 177.6 / 444 = 0.4 hours

Estimated endurance = 24 minutes.

The estimated endurance of 24 minutes is based on an assumed average battery current of 20 A and 80% usable battery capacity. This is a theoretical estimate and does not account for variations in current consumption during take-off, tracking, manoeuvring and landing.

Energy required for a 20-minute mission:

E = 444 × (20 / 60)

E = 148 Wh

Estimated usable energy margin:

177.6 - 148 = 29.6 Wh

The estimated endurance is above the required 20-minute mission duration, including the 3-minute hover-and-track phase. However, actual flight time may be lower due to the additional camera payload, mounting hardware, propeller efficiency and flight conditions. The endurance requirement must therefore be confirmed through testing with the complete payload installed.

## 4. Pre-flight and assembly checklist

### 4.1 Wiring order

1. Mount the four motors securely on the frame.
2. Install the ESCs and connect each motor to its ESC.
3. Connect ESC power leads to the power distribution system.
4. Connect the power module to the Pixhawk 6C.
5. Connect ESC signal and ground wires to the appropriate flight-controller outputs.
6. Connect GPS, telemetry and receiver.
7. Connect and secure the downward-facing camera.
8. Inspect all electrical connections and verify polarity before connecting the battery.

### 4.2 ESC calibration and configuration

- Verify motor and ESC specifications and electrical compatibility.
- Confirm that the selected propellers are compatible with the motors and frame.
- Configure the ESC protocol supported by the selected hardware and PX4.
- Perform ESC calibration only if required by the selected ESC protocol.
- Verify motor order and rotation direction using a props-off test.
- Confirm that all four motors respond correctly to flight-controller commands.

### 4.3 Props-off bench test

- Remove all propellers before powering the system for bench testing.
- Verify flight-controller sensor calibration.
- Check GPS and telemetry operation.
- Verify motor numbering and rotation direction.
- Test arming and disarming procedures.
- Verify offboard communication and failsafe behaviour.
- Confirm that no unexpected motor activation occurs.
- Inspect the battery for swelling, physical damage and damaged connectors.
- Verify battery voltage and polarity before connecting it to the aircraft.

### 4.4 Centre-of-gravity check

- Install the battery and camera in their final positions.
- Check that the centre of gravity is close to the geometric centre of the frame.
- Ensure the aircraft is balanced in both longitudinal and lateral directions.
- Secure all cables and payload mounting points.

## 5. Conclusion

The proposed quadrotor design is based on the Holybro X650 Development Kit and includes a 150 g downward-facing camera for the UAV-UGV tracking mission. Based on the preliminary take-off mass estimate of 3.45 kg, the calculated thrust-to-weight ratio is approximately 2.23:1, using the manufacturer's motor test data as a reference. The theoretical endurance is estimated at 24 minutes based on an assumed average battery current of 20 A and 80% usable battery capacity.

The estimated endurance is above the required 20-minute mission duration, including the 3-minute hover-and-track phase. However, the actual thrust, current consumption and flight endurance must be verified with the selected propellers and complete payload before the aircraft is considered ready for operation.

## 6. References

1. Holybro, "X650 Development Kit – Specifications and Components."
   https://holybro.com/products/x650-development-kit

2. T-MOTOR, "MN4014 KV330 Motor – Test Data."
   https://store.tmotor.com/product/mn4014-kv330-motor-navigator-type.html