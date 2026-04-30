#include <iostream>
#include <vector>
#include <cstdlib>
#include <string>

int main() {
    std::vector<int> widths = { 50, 100, 200, 500, 1024, 2048, 4096 };
    std::vector<int> heights = { 50, 100, 200, 500, 1024, 2048, 4096 };
    std::vector<int> agents = { 5, 10, 20, 50, 100, 200, 500, 1000};

    // Write CSV header
    std::system("echo width,height,agents,runtime,memory,optimality,averageMakespan > results.csv");
    std::system("mkdir agents");

    for (int w : widths) {
        for (int h : heights) {
            for (int a : agents) {

                std::cout << "Running: "
                    << w << "x" << h
                    << ", agents=" << a << std::endl;

                std::string cmd =
                    "\"C:\\Users\\matth\\Documents\\Uni\\Year 3\\Individual project\\Individual Project 1\\x64\\Release\\Individual Project 1.exe\" " +
                    std::to_string(w) + " " +
                    std::to_string(h) + " " +
                    std::to_string(a);
                
                //std::cout << "CMD: " << cmd << std::endl;
                std::system(cmd.c_str());
            }
        }
    }

    std::cout << "Done!\n";
    return 0;
}