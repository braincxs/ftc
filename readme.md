# Things needed to do: 
- optimize the intake with the intake rpm thing (Xin Bing) By Wednesday
- making all the function as simple as possible to combine (Brian)
- tune shoot from anywhere (Brian)
- do pedro path and auto (Xiao Pei) By Wednesday
- tune flower ramp and gate (Kc)
- test if the turret will target a different hive if move half of the field
  
___

# Current main files: 
### 1. turret tracking, movement and intake(not optimize):
   - tracking.java
   - tracking_lib.java
   - neutral_lib.java (Drive train)
   - constants.java
     
joystick - movement
y - intake and transfer\
x - reverse of intake and transfer\
a - manual tracking\
b - reset position of turret
     
### 2. shooting code:
   - Pidfone.java
   - shooter_pidf.java
     
y - intake and transfer\
b - reverse of intake and transfer\
a - toggle shooter

___
# all components name:
1. turret servo left: sl
2. turret servo right: sr
3. shooter servo : sservo
4. flower ramp : floramp (FORWARD)
5. shooter gate : gate (Unknow)
6. front left motor(drivetrain): fl (REVERSE)
7. front right motor(drivetrain): fr (FORWARD)
8. back left motor(drivetrain): bl (REVERSE)
9. back right motor(drivetrain): br (REVERSE)
10. intake motor: int (FORWARD)
11. transfer motor: trans (REVERSE)
12. shooter motor: sht
13. control hub imu: imu

___
## remember
- Copy gradle and then sync it before starting
- look inside of codes to see all variables that can be change to fix an error
- not use ai to redo the same function or rewrite an entire code
- find linked files that uses lib to see how to combine
- move all function, motor names to a library file and move all loops to a teleop file
