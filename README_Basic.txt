Design of Close-Loop Inverse Kinematic Algorithms and their Application to the Arduino Braccio
A Mechanical Engineering BEng Final Year Dissertation Project — Tom Patrick

It is highly recommended to use the GITHUB instead: https://github.com/MechMadness/Surrey_Braccio This README and folder is a simplied version of what is on GITHUB.

A toolkit for designing, solving, and validating inverse kinematic strategies in MATLAB/Simulink.
Converts manipulator trajectories from operational space to joint space and applies them to the
Arduino Braccio robotic arm, with support for real-time hardware playback and data analysis.

Note: A DEAD SWITCH/ JUMPER WIRE MUST BE CONNECTED BETWEEN PIN 53 AND GROUND OR THE ARM WILL NOT OPERATE WHEN USING THE CUSTOM FIRMWARE.

!!! A 3-part video series should be availbile in a seperate folder showcasing full installation and operation. !!!

Joint lengths (URDF): [0.0085  0.0682  0.1252  0.1252  0.061578  0.133766] m

Prerequisites:	
		MATLAB R2025b or newer
		Simulink
		Simscape
		Simscape Multibody
		Instrument Control Toolbox

Recommended:	
		Robotics System Toolbox
		Control System Toolbox
		Symbolic Math Toolbox
		MATLAB Support Package for Arduino Hardware

Arduino:	
		Arduino IDE 2.3.8 or newer
		Standard Servo Library
		Arduino AVR Boards (for Arduino Mega2560)

Hardware:	
		Arduino Braccio robotic arm (optional)
		Servo potentiometer modification required to use sensor feedback
		(4th pin on each servo connecting signal wire to Arduino pins A10–A15)


/DIRECTORY CONTENTS ------------------------------------------------------------------------------------------

/Braccio_Arduino_Driver/  - Contains the custom Arduino firmware for sending and receiving
                            joint angle commands over serial.

/Braccio_CAD/             - Contains the full mechanical CAD assembly of the Arduino Braccio.

/Final results featured   - Contains the final results data used in the dissertation report.
in report/

/Surrey_URDF/             - Contains the CAD-accurate URDF describing joint structure,
                            hierarchy, and link lengths.

/images/                  - Contains images used in the README and project documentation.

Basic_Digital_Manipulator.slx
Basic_Real_Manipulator.slx
IK_Player_Latest_PI-FB.slx
IK_Solver_Latest.slx
LEGACY_IK_Player.slx
LEGACY_IK_Real_Time.slx
LEGACY_IK_Sem1_End.slx
License.txt
README.md
ROBOT_DATA_INTERPRETER.mlx
Robot_data_comparison_generator.mlx
Trajectory_Plotter.mlx


/SIMULINK FILES -----------------------------------------------------------------------------------------------

IK_Solver_Latest.slx
	The primary offline inverse kinematics solver. Computes joint trajectories for a given
	Cartesian path using a Jacobian pseudo-inverse method incorporating path position and
	velocity. Based on equation 3.72 from Robotics: Modelling, Planning and Control
	(Siciliano et al.). Includes a Simscape Multibody digital twin for real-time visualisation.
	The robot follows a circular trajectory defined by sine functions. A 10-second convergence
	period is included at the start of each run. Requires a continuous solver.

IK_Player_Latest_PI-FB.slx
	Plays pre-computed angle trajectories from IK_Solver_Latest onto the physical Braccio arm
	over serial. Features a tuned PI feedback controller for improved path accuracy and
	smoothness. Also receives and logs sensor data from modified Braccio arms, computes forward
	kinematics from sensor readings, and stores all data for use with ROBOT_DATA_INTERPRETER.
	Default COM port is COM5 — change this to match the connected hardware before use.
	Requires Braccio_Arduino_Driver.ino to be flashed to the target hardware.

Basic_Digital_Manipulator.slx
	Allows manual control of the digital twin joint angles using sliders or numeric inputs.
	Useful for visualisation, calibration reference, and generating figures.

Basic_Real_Manipulator.slx
	Allows manual control of the real Braccio hardware using sliders or numeric inputs.
	Runs on the Braccio Arduino hardware — use the Monitor & Tune play button, not the
	standard run button. Note: this will overwrite the Arduino firmware; re-flash
	Braccio_Arduino_Driver.ino before using the player or real-time solver again.

LEGACY_IK_Player.slx
	Earlier version of the IK player without the PI feedback controller. Functional but
	significantly less accurate at trajectory following. Retained for comparison purposes.

LEGACY_IK_Real_Time.slx
	Earlier real-time solver using a damped least-squares method. Accepts XYZ position input
	and converges the end effector on the target point. Discontinued in favour of pre-computed
	trajectories with velocity information. Requires Braccio_Arduino_Driver.ino.

LEGACY_IK_Sem1_End.slx
	The solver used during the end-of-semester-1 presentation. Digital model only.
	Non-continuous integrators cause slow, unsmooth motion. Fully discontinued and
	superseded by IK_Solver_Latest and the associated workflow.


/MATLAB FILES -------------------------------------------------------------------------------------------------

ROBOT_DATA_INTERPRETER.mlx
	Primary data analysis script. Reads workspace variables output by IK_Solver_Latest and
	IK_Player_Latest and generates plots for: end effector XYZ position (from forward
	kinematics), desired XYZ input, positional error, and real measured position from
	hardware sensors. Also plots commanded and measured joint angles q1–q5 with joint limit
	markers. Automatically saves all graphs as PNGs and as MATLAB figure files to a
	timestamped folder of the user's choosing. Custom file name prefix can be set at line 14.
	Note: PNG export has known instability (MATLAB bug); .fig outputs are reliable.

Robot_data_comparison_generator.mlx
	Comparison tool for analysing two separate runs side by side. Prompts the user to select
	two output folders generated by ROBOT_DATA_INTERPRETER and overlays their results on
	combined graphs (e.g. both 3D trajectory plots on the same axes). Results are saved to a
	new folder alongside the first selected run. The optional variable FLIP_RUN_B_ANGLES can
	be used to mirror the second run's angle data — useful when comparing no-cost-function
	solver outputs. XYZ overlay graphs are known to be bugged at this time.

Trajectory_Plotter.mlx
	Generates trajectory plots used in the dissertation report. Produces a 3D trajectory
	plot and position, velocity, and acceleration vs. time graphs for the planned path.


/WORKFLOW ----------------------------------------------------------------------------------------------------

Typical usage follows this sequence:

1. Flash Braccio_Arduino_Driver.ino to the Arduino Mega2560.
2. Run IK_Solver_Latest.slx to compute joint trajectories and view the digital model.
3. Run IK_Player_Latest_PI-FB.slx to play the trajectory on the real arm and collect data.
4. Run ROBOT_DATA_INTERPRETER.mlx to analyse and export results.

For manual hardware control, use Basic_Real_Manipulator.slx independently of the above.
For manual digital model control, use Basic_Digital_Manipulator.slx independently of the above.
