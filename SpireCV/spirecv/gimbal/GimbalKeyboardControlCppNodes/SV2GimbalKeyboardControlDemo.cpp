#include <iostream>
#include <string>
// 包含SpireMS SDK头文件
#include <sms_core.h>
#include "sv2_gimbal_keyboard.h"

//sudo apt-get update
//sudo apt-get install libncurses5-dev libncursesw5-dev

using namespace std;


const char *about = "Gimbal KeyBoardControl Demo";
const char *keys =
    "{@job_name      |<none> | The node's job name }"
    "{@param_file    |<none> | GimbalKeyBoardCppNode's parameters }";

int main(int argc, char *argv[])
{
    std::string job_name = "live";
    std::string config = "";

    if (argc < 2)
    {
        std::cout << "Please input SpireCV Config." << std::endl;
    }
    config = argv[1];
    if (argc > 2)
    {
        job_name = argv[2];
    }

    sv2::GimbalKeyBoardCppNode node(job_name, config);
    node.start();
    node.join();
    return 0;
}

