// Offline (deterministic) rosbag runner for CamVox and for the ORB-SLAM2 baselines.
// Reads /isee_rgb + /isee_depth (lidar-projected depth) from a CamVox bag and feeds them
// to System::TrackRGBD (CamVox or ORB-SLAM2) or System::TrackMonocular (ORB-SLAM2 mono).
// Compile with -DUSE_CAMVOX or -DUSE_ORBSLAM2.
#include <iostream>
#include <deque>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Image.h>
#include <cv_bridge/cv_bridge.h>
#include "System.h"

#ifdef USE_CAMVOX
namespace SLAMNS = Camvox;
#define SYSNAME "CamVox"
#else
namespace SLAMNS = ORB_SLAM2;
#define SYSNAME "ORB-SLAM2"
#endif

using namespace std;

int main(int argc, char **argv)
{
    if (argc < 6) {
        cerr << "Usage: " << argv[0] << " rgbd|mono vocabulary settings bag out_prefix [max_frames=0] [rate=1.0] [skip_s=0]" << endl;
        return 1;
    }
    string mode = argv[1];
    bool mono = (mode == "mono");
    int max_frames = argc > 6 ? atoi(argv[6]) : 0;
    double rate = argc > 7 ? atof(argv[7]) : 1.0;   // playback rate for real-time pacing (<=0: as fast as possible)
    double skip_s = argc > 8 ? atof(argv[8]) : 0.0;
#ifdef USE_CAMVOX
    if (mono) { cerr << "CamVox only implements RGB-D" << endl; return 1; }
    SLAMNS::System SLAM(argv[2], argv[3], SLAMNS::System::RGBD, false);
#else
    SLAMNS::System SLAM(argv[2], argv[3], mono ? SLAMNS::System::MONOCULAR : SLAMNS::System::RGBD, false);
#endif
    rosbag::Bag bag;
    bag.open(argv[4], rosbag::bagmode::Read);
    vector<string> topics = {"/isee_rgb", "/isee_depth"};
    rosbag::View view(bag, rosbag::TopicQuery(topics));
    deque<sensor_msgs::ImageConstPtr> qrgb, qd;
    int n = 0, nok = 0, nlost = 0;
    double t0 = -1, ttrack_sum = 0;
    auto wall0 = chrono::steady_clock::now();
    for (const rosbag::MessageInstance &m : view) {
        sensor_msgs::ImageConstPtr img = m.instantiate<sensor_msgs::Image>();
        if (!img) continue;
        if (m.getTopic() == "/isee_rgb") qrgb.push_back(img); else qd.push_back(img);
        // pair by closest stamp (|dt| < 20 ms)
        while (!qrgb.empty() && !qd.empty()) {
            double tr = qrgb.front()->header.stamp.toSec(), td = qd.front()->header.stamp.toSec();
            if (fabs(tr - td) < 0.02) {
                auto rgb = qrgb.front(), dep = qd.front(); qrgb.pop_front(); qd.pop_front();
                if (t0 < 0) t0 = tr;
                if (tr - t0 < skip_s) continue;
                cv_bridge::CvImageConstPtr crgb = cv_bridge::toCvShare(rgb);
                auto ts = chrono::steady_clock::now();
#ifndef USE_CAMVOX
                if (mono) SLAM.TrackMonocular(crgb->image, tr);
                else
#endif
                {
                    cv_bridge::CvImageConstPtr cd = cv_bridge::toCvShare(dep);
                    SLAM.TrackRGBD(crgb->image, cd->image, tr);
                }
                double dt = chrono::duration<double>(chrono::steady_clock::now() - ts).count();
                ttrack_sum += dt;
                int st = SLAM.GetTrackingState();
                if (st == 2) nok++; else if (st == 3) nlost++;
                n++;
                if (n % 50 == 0)
                    printf("[runner] %s %s frame %d t=%.1fs state=%d ok=%d lost=%d mean_track=%.1fms\n", SYSNAME, mode.c_str(), n, tr - t0, st, nok, nlost, 1000 * ttrack_sum / n);
                fflush(stdout);
                if (rate > 0 && dt < 0.1 / rate) usleep((useconds_t)((0.1 / rate - dt) * 1e6));
                if (max_frames > 0 && n >= max_frames) goto done;
            } else if (tr < td) qrgb.pop_front(); else qd.pop_front();
        }
    }
done:
    bag.close();
    double wall = chrono::duration<double>(chrono::steady_clock::now() - wall0).count();
    printf("[runner] %s %s finished: frames=%d tracked_ok=%d lost=%d mean_track=%.1fms wall=%.1fs\n", SYSNAME, mode.c_str(), n, nok, nlost, 1000 * ttrack_sum / max(n, 1), wall);
    fflush(stdout);
    string out = argv[5];
#ifdef USE_CAMVOX
    // same order as camvox/online/src/ros_rgbd.cc
    {   // bounded wait (the flags are uninitialised members upstream; dense mapping can be very slow on CPU)
        double wmax = getenv("CAMVOX_PCD_WAIT_S") ? atof(getenv("CAMVOX_PCD_WAIT_S")) : 10.0;
        auto w0 = chrono::steady_clock::now();
        while ((SLAM.mpPointCloudMapping->loopbusy || SLAM.mpPointCloudMapping->cloudbusy) &&
               chrono::duration<double>(chrono::steady_clock::now() - w0).count() < wmax) usleep(1000);
        printf("[runner] point-cloud mapping wait %.1fs (loopbusy=%d cloudbusy=%d)\n",
               chrono::duration<double>(chrono::steady_clock::now() - w0).count(),
               (int)SLAM.mpPointCloudMapping->loopbusy, (int)SLAM.mpPointCloudMapping->cloudbusy);
        fflush(stdout);
    }
    SLAM.SaveTrajectoryTUM(out + "_CameraTrajectory.txt");
    SLAM.SaveKeyFrameTrajectoryTUM(out + "_KeyFrameTrajectory.txt");
    SLAM.mpPointCloudMapping->bStop = true;
    if (getenv("CAMVOX_SAVE_PCD")) SLAM.SavePointCloud();
    SLAM.Shutdown();
#else
    SLAM.Shutdown();
    if (!mono) SLAM.SaveTrajectoryTUM(out + "_CameraTrajectory.txt");
    SLAM.SaveKeyFrameTrajectoryTUM(out + "_KeyFrameTrajectory.txt");
#endif
    printf("[runner] saved %s_*Trajectory.txt\n", out.c_str());
    fflush(stdout);
    _exit(0);
}
