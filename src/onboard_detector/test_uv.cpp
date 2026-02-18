#include<bits/stdc++.h>
// #include <onboard_detector/uvDetector.h>
#include "uvDetector.h"

#include <filesystem>
namespace fs = std::filesystem;
using namespace std;
// std::string path = "/workspace/";
int main(){
    // vector<string>test_set = {"1.png","2.png","3.png","4.png","5.png","6.png"};
    // for(int i=0;i<test_set.size();i++){
    string IMG_Path="/workspace/images/depth/depth_0.png";
    cv::Mat img = cv::imread(IMG_Path, cv::IMREAD_UNCHANGED);
    std::cout << img.type() << std::endl;

    // cv::Mat img = cv::imread(IMG_Path, cv::IMREAD_GRAYSCALE); // single channel
    // string final_path = path + "output/" + std::to_string(i);
    if(img.empty()) {
    std::cout << "Failed to load image!" << std::endl;
    return 0;
    }
    cv::imshow("Depth", img);
    cv::waitKey(0);
    // string final_path = "/workspace/output";
    // cout<<0<<endl;
    // onboardDetector::UVdetector U_mapdetector = onboardDetector::UVdetector();
    // cout<<1<<endl;
    // U_mapdetector.readdepth(img);
    // cout<<2<<endl;
    // U_mapdetector.detect(final_path+"/umap_goat.png");
    // cout<<3<<endl;
    // U_mapdetector.display_U_map(final_path+"/umap.png");
    // U_mapdetector.display_bird_view(final_path+"/birdview.png");
    // U_mapdetector.extract_3Dbox(final_path+"/3dbox.png");
    // U_mapdetector.display_depth(final_path+"/depth_map.png");
    }


