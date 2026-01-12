#include <iostream>
#include <string>
// 包含SpireMS SDK头文件
#include <sms_core.h>
#include "sv2_mot.h"


using namespace std;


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

    sv2::MultipleObjectTrackerNode node(job_name, config);
    node.start();
    node.join();
    return 0;
}
