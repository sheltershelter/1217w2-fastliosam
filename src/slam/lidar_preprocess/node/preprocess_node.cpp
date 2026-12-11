#include "lidar_preprocess/preprocess.h"


int main(int argc, char **argv)
{
    ros::init(argc, argv, "lidar_preprocess");

    {
        Preprocessor app;
        app.Run();
    }
    // Release the compatibility node before static middleware objects are destroyed.
    ros::global_node().reset();

    return 0;
}
