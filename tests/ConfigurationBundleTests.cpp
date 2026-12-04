#include "traffic/ConfigurationBundle.hpp"
#include "traffic/NodeGraph.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
using namespace traffic;
namespace {
void need(bool condition,const char* text){if(!condition)throw std::runtime_error(text);}
template<class F> void rejects(F f,const char* message){bool failed=false;try{f();}catch(const std::exception&){failed=true;}need(failed,message);}
void write(const std::filesystem::path& path,const std::string& bytes){std::ofstream out(path,std::ios::binary);out.write(bytes.data(),bytes.size());}
}
int main(){try{
    const auto folder=std::filesystem::temp_directory_path()/std::filesystem::u8path("traffic-bundle-"+std::to_string(std::random_device{}()));
    const auto file=folder/std::filesystem::u8path(u8"Thiết lập.traffic");
    const ConfigurationBundle data{{"map",std::string("a\0b",3)},{"nodes","network"},{"signals","lights"},{"settings",u8"Unicode: đường phố\n"}};
    saveConfigurationBundle(file.u8string(),data);need(loadConfigurationBundle(file.u8string())==data,"Bundle did not preserve binary/Unicode assets");
    const auto original=readConfigurationAsset(file);auto newer=data;newer["settings"]="changed";saveConfigurationBundle(file.u8string(),newer);
    need(loadConfigurationBundle(file.u8string())==newer,"Atomic overwrite did not replace existing setup");
    rejects([&]{saveConfigurationBundle(file.u8string(),{{"../outside","bad"}});},"Archive accepted a path as an entry name");
    need(loadConfigurationBundle(file.u8string())==newer,"Failed save damaged the previous configuration");
    auto corrupt=original;corrupt.back()^=1;write(file,corrupt);rejects([&]{loadConfigurationBundle(file.u8string());},"Damaged asset passed checksum validation");
    write(file,original.substr(0,original.size()-1));rejects([&]{loadConfigurationBundle(file.u8string());},"Truncated setup was accepted");
    corrupt=original;corrupt[15]=99;write(file,corrupt);rejects([&]{loadConfigurationBundle(file.u8string());},"Unknown archive version was accepted");
    ConfigurationAssets assets;rejects([&]{assets.write("../escape.pt","bad");},"Bundled assets escaped their private directory");
    const auto model=assets.write("traffic_policy (7).pt",data.at("map"));need(readConfigurationAsset(model)==data.at("map"),"Model extraction changed binary data");
    NodeGraph graph;graph.addNode({0,0});graph.addNode({10,0});graph.connect(0,1,3.5,8);
    const auto network=folder/"preserved.nodes";graph.save(network.u8string());const auto good=readConfigurationAsset(network);
    graph.connections[0].laneCount=0;rejects([&]{graph.save(network.u8string());},"Invalid lane edits were saved");
    need(readConfigurationAsset(network)==good,"Network validation truncated the previous file");
    std::cout<<"Portable configuration archive, Unicode, atomic replacement, version/checksum/length validation and confined assets passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
