#include "park_props.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <cstring>

int main(int argc,char** argv) {
  using namespace parkgen;
  using namespace trails::mapfmt;
  if(argc!=2){std::cerr<<"Usage: TrailsParkGen <output.map>\n";return 2;}
  try{
    Field field;
    Props props(field);
    props.timber();
    props.scatter();
    Header header{};
    std::memcpy(header.magic,kMagic,4);
    header.gridX=nx;header.gridZ=nz;header.originX=-80;header.originZ=-105;
    header.stepX=float(dx);header.stepZ=float(dz);
    header.spawnZ=-98;header.spawnX=float(lines[1].x(-98));header.spawnYaw=float(atan(lines[1].slope(-98)));
    header.decorationVertices=uint32_t(props.vertices.size());
    std::vector<int16_t> heights;
    heights.reserve(nx*nz);
    for(double h:props.ground){
      if(!std::isfinite(h)||abs(h*kHeightScale)>32767)throw std::runtime_error("invalid height");
      heights.push_back(int16_t(lround(h*kHeightScale)));
    }
    std::filesystem::path out=argv[1],temp=out;temp+=".tmp";
    std::ofstream file;file.exceptions(std::ios::failbit|std::ios::badbit);
    file.open(temp,std::ios::binary|std::ios::trunc);
    auto write=[&](auto* p,size_t n){file.write(reinterpret_cast<const char*>(p),sizeof(*p)*n);};
    write(&header,1);write(heights.data(),heights.size());write(field.color.data(),field.color.size());
    write(props.vertices.data(),props.vertices.size());file.close();
    std::filesystem::rename(temp,out);
    std::cout<<(nx-1)*(nz-1)*2<<" ground triangles, "<<props.vertices.size()/3<<" scenery triangles\n";
    return 0;
  }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
