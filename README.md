3D Collaborative A*

Description:
This software is the main study of the dissertation, using Collaborative A* to provide paths to multiple agents in a 3D space. The software can be used to take in the map sizes, number of agents, and any map obstacles. The program takes these and calculates paths for each agent, outputting the paths to files in the 'agents' folder and outputting computation time, peak memory usage, path optimality and makespan a csv file called 'results.csv'

Installation:
To install, clone the repository to Visual Studio. C++ compiler and libraries required.

Running the code:
To run the code, go to ConsoleApplication2.cpp. Replace the directory in cmd to the directory on your machine that points to the Individual Project 1.exe file. Replace the values in heights, widths and agents as desired. If obstacles are needed, these can be added to the 'run simulation' function in the Individual Project 1.cpp file using the included obstacle functions. Build the code before running then run from ConsoleApplication2.

Details:
As it is run from the secondary project, everything is abstracted away. Currently, to change the depth of the map, the Individual Project 1 file must be edited (in the runSimulation function). The solution must then be rebuilt before running. With some minor tweaks this can be added as a variable passed through by ConsoleApplication2, specifically in the main loop of Individual project 1 where the number of arguments must be increased in the initial check, then have it passed through in the runSimulation function.
