# Things needed to do: 
- Combining shooting code with turret code, best is to insert the shooting code's function into tracking.java  (Xin Bing)
- optimize the intake with the intake rpm thing (Xin Bing)
- making all the function as simple as possible to combine (Brian)
- shoot a high arc from anywhere. Use tracking.java use get distance and add a function to manually adjust rpm and servo angle in tracking (Xiao pei)
- do pedro path and auto (Xiao Pei)
- anything else (Kc)
___

# Current main files: 
### 1. turret tracking, movement and intake(not optimize):
   - tracking.java
   - tracking_lib.java
   - neutral_lib.java (Drive train)
   - constants.java
     
joystick - movement
y - intake and transfer /
x - reverse of intake and transfer /
a - manual tracking /
b - reset position of turret /
     
### 2. shooting code:
   - Pidfone.java
   - shooter_pidf.java
     
y - intake and transfer /
b - reverse of intake and transfer /
a - toggle shooter /

___
# all components name:
1. turret servo left: sl
2. turret servo right: sr
3. shooter servo : sservo
4. front left motor(drivetrain): fl (REVERSE)
5. front right motor(drivetrain): fr (FORWARD)
6. back left motor(drivetrain): bl (REVERSE)
7. back right motor(drivetrain): br (REVERSE)
8. intake motor: int (FORWARD)
9. transfer motor: trans (REVERSE)
10. shooter motor: sht
11. control hub imu: imu

___
## remember
- Copy gradle and then sync it before starting
- look inside of codes to see all variables that can be change to fix an error
- not use ai to redo the same function or rewrite an entire code
- find linked files that uses lib to see how to combine
- move all function, motor names to a library file and move all loops to a teleop file
