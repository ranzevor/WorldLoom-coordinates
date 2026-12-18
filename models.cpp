#include <worldloom/sdk/v1/calculation.hpp>

#include <worldloom/driver/chart_geometry.hpp>

#include <array>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <utility>

namespace worldloom::apps::computation {
namespace {
using core::Value;
using core::i32;
using Arguments=std::span<const i32>;
namespace sphere=driver::sphere;

constexpr double unit=std::numbers::pi/180000.;
bool Latitude(i32 value) { return value>=-90000 && value<=90000; }
bool Invalid(std::string& error,const char* message) {
    error=message;
    return false;
}

template<int component>
bool Travel(Arguments a,i32& result,std::string& error) {
    if (!Latitude(a[0])) return Invalid(error,"出发纬度应在正负 90000 毫度内");
    const auto end=sphere::Travel({{a[0]*unit,a[1]*unit},a[2]*unit},a[3]*unit);
    const std::array values{end.position.latitude,end.position.longitude,end.bearing};
    result=static_cast<i32>(std::round(values[component]/unit));
    if (component==1 && result==180000) result=-180000;
    if (component==2 && result<0) result+=360000;
    return true;
}

bool Distance(Arguments a,i32& result,std::string& error) {
    if (!Latitude(a[0]) || !Latitude(a[2]) || a[4]<=0)
        return Invalid(error,"请提供有效纬度和正半径");
    const auto distance=std::round(a[4]*sphere::Separation({a[0]*unit,a[1]*unit},{a[2]*unit,a[3]*unit}));
    if (distance>(std::numeric_limits<i32>::max)()) return Invalid(error,"球面距离超出整数范围，请改用较大的长度单位");
    result=static_cast<i32>(distance);
    return true;
}

double Phase(i32 time,i32 period,i32 offset) {
    return (time%period)*(2*std::numbers::pi/period)+offset*unit;
}

bool Declination(Arguments a,i32& result,std::string& error) {
    if (a[1]<=0 || !Latitude(a[2])) return Invalid(error,"公转周期应为正，倾角应在正负 90000 毫度内");
    result=static_cast<i32>(std::round(sphere::Declination(a[2]*unit,Phase(a[0],a[1],a[3]))/unit));
    return true;
}

bool Elevation(Arguments a,i32& result,std::string& error) {
    if (!Latitude(a[0]) || !Latitude(a[2]) || a[4]<=0) return Invalid(error,"请提供有效纬度、赤纬和正太阳日周期");
    const double angle=sphere::Elevation({a[0]*unit,a[1]*unit},a[2]*unit,Phase(a[3],a[4],a[5]));
    result=static_cast<i32>(std::round(angle/unit));
    return true;
}

bool Light(Arguments a,i32& result,std::string& error) {
    if (!Latitude(a[0]) || a[1]<0) return Invalid(error,"请提供有效高度角和非负直射强度");
    result=a[0]>0 ? static_cast<i32>(std::floor(std::sin(a[0]*unit)*a[1]+0.500000001)) : 0;
    return true;
}


using Scalar=Provider::Scalar;
using Readings=std::span<const Scalar>;
namespace chart=driver::chart;

template<std::size_t N>
bool Coordinates(Readings args,std::array<double,N>& values,std::string& error) {
    if (args.size()!=N) return Invalid(error,"空间模型端口数不符");
    for (std::size_t index=0;index<N;++index) {
        const auto& value=args[index];
        if (!value.IsNumeric() || !typed::Valid(value)) return Invalid(error,"坐标、长度和时间需要有限数值");
        values[index]=typed::Real(value);
    }
    return true;
}

bool Put(double value,Scalar& result,std::string& error) {
    result=Scalar(value);
    return typed::Valid(result) || Invalid(error,"空间模型结果超出可表示的数值范围");
}

double Turn(double angle) {
    const auto reduced=std::fmod(angle,360000.);
    return reduced<0?reduced+360000.:reduced;
}

template<int component>
bool RealTravel(Readings args,Scalar& result,std::string& error) {
    std::array<double,4> a{};
    if (!Coordinates(args,a,error)) return false;
    if (std::abs(a[0])>90000) return Invalid(error,"纬度应在正负 90000 毫度内");
    const auto end=sphere::Travel({{a[0]*unit,std::remainder(a[1],360000.)*unit},Turn(a[2])*unit},
        std::remainder(a[3],360000.)*unit);
    if (component==0) return Put(end.position.latitude/unit,result,error);
    if (component==1) {
        const auto lon=end.position.longitude/unit;
        return Put(lon>=180000?lon-360000:lon,result,error);
    }
    return Put(Turn(end.bearing/unit),result,error);
}

bool RealDistance(Readings args,Scalar& result,std::string& error) {
    std::array<double,5> a{};
    if (!Coordinates(args,a,error)) return false;
    if (std::abs(a[0])>90000 || std::abs(a[2])>90000 || a[4]<=0) return Invalid(error,"请提供有效纬度和正半径");
    const auto arc=sphere::Separation({a[0]*unit,std::remainder(a[1],360000.)*unit},
                                      {a[2]*unit,std::remainder(a[3],360000.)*unit});
    return Put(arc*a[4],result,error);
}

double RealPhase(double time,double period,double offset) {
    return std::remainder(time,period)/period*(2*std::numbers::pi)+std::remainder(offset,360000.)*unit;
}

bool RealDeclination(Readings args,Scalar& result,std::string& error) {
    std::array<double,4> a{};
    if (!Coordinates(args,a,error)) return false;
    if (a[1]<=0 || std::abs(a[2])>90000) return Invalid(error,"公转周期应为正，倾角应在正负 90000 毫度内");
    return Put(sphere::Declination(a[2]*unit,RealPhase(a[0],a[1],a[3]))/unit,result,error);
}

bool RealElevation(Readings args,Scalar& result,std::string& error) {
    std::array<double,6> a{};
    if (!Coordinates(args,a,error)) return false;
    if (std::abs(a[0])>90000 || std::abs(a[2])>90000 || a[4]<=0)
        return Invalid(error,"请提供有效的纬度、赤纬及太阳日周期");
    return Put(sphere::Elevation({a[0]*unit,std::remainder(a[1],360000.)*unit},a[2]*unit,
        RealPhase(a[3],a[4],a[5]))/unit,result,error);
}

bool RealLight(Readings args,Scalar& result,std::string& error) {
    std::array<double,2> a{};
    if (!Coordinates(args,a,error)) return false;
    if (std::abs(a[0])>90000 || a[1]<0) return Invalid(error,"请提供有效高度角和非负直射强度");
    return Put(a[0]>0?std::sin(a[0]*unit)*a[1]:0.,result,error);
}

std::optional<chart::Metric> Chart(Readings args,std::string& error) {
    const auto* name=args.empty()?nullptr:std::get_if<std::string>(&args[0].StorageValue());
    if (name) if (const auto geometry=chart::Geometry(*name)) return geometry;
    error="空间类型需要 plane、torus、sphere 或 poincare";
    return {};
}

template<int component>
bool Advance(Readings args,Scalar& result,std::string& error) {
    const auto metric=Chart(args,error);
    std::array<double,5> a{};
    if (!metric || !Coordinates(args.subspan(1),a,error)) return false;
    const auto end=chart::Travel(*metric,{a[0],a[1]},Turn(a[2])*unit,a[3],a[4]);
    if (!end) return Invalid(error,"行程超出图层范围，或半径、坐标无效");
    const double values[]{end->point.u,end->point.v,Turn(end->bearing/unit)};
    return Put(values[component],result,error);
}

template<bool course>
bool Leg(Readings args,Scalar& result,std::string& error) {
    const auto metric=Chart(args,error);
    std::array<double,course?4:5> a{};
    if (!metric || !Coordinates(args.subspan(1),a,error)) return false;
    const chart::Point start{a[0],a[1]},end{a[2],a[3]};
    if (!chart::Inside(*metric,start) || !chart::Inside(*metric,end)) return Invalid(error,"坐标超出图层");
    if constexpr (course) {
        const auto direction=chart::InitialCourse(*metric,start,end);
        if (!direction) return Invalid(error,"重合点或对跖点没有唯一的最短航向");
        return Put(Turn(*direction/unit),result,error);
    } else {
        if (a[4]<=0) return Invalid(error,"图层半径需要正数");
        return Put(chart::Segment(*metric,start,end).Length(a[4]),result,error);
    }
}

namespace native=worldloom::package::native;
constexpr Provider functions[]{
    {4,Travel<0>,nullptr},
    {4,Travel<1>,nullptr},
    {4,Travel<2>,nullptr},
    {5,Distance,nullptr},
    {4,Declination,nullptr},
    {6,Elevation,nullptr},
    {2,Light,nullptr},
    {4,nullptr,RealTravel<0>},
    {4,nullptr,RealTravel<1>},
    {4,nullptr,RealTravel<2>},
    {5,nullptr,RealDistance},
    {4,nullptr,RealDeclination},
    {6,nullptr,RealElevation},
    {2,nullptr,RealLight},
    {6,nullptr,Advance<0>},
    {6,nullptr,Advance<1>},
    {6,nullptr,Advance<2>},
    {6,nullptr,Leg<false>},
    {5,nullptr,Leg<true>},
};
constexpr native::Service capabilities[]{
    native::Provide("calculation","sphere.latitude.v1",functions[0]),
    native::Provide("calculation","sphere.longitude.v1",functions[1]),
    native::Provide("calculation","sphere.bearing.v1",functions[2]),
    native::Provide("calculation","sphere.distance.v1",functions[3]),
    native::Provide("calculation","sphere.declination.v1",functions[4]),
    native::Provide("calculation","sphere.elevation.v1",functions[5]),
    native::Provide("calculation","sphere.light.v1",functions[6]),
    native::Provide("calculation","sphere.latitude.v2",functions[7]),
    native::Provide("calculation","sphere.longitude.v2",functions[8]),
    native::Provide("calculation","sphere.bearing.v2",functions[9]),
    native::Provide("calculation","sphere.distance.v2",functions[10]),
    native::Provide("calculation","sphere.declination.v2",functions[11]),
    native::Provide("calculation","sphere.elevation.v2",functions[12]),
    native::Provide("calculation","sphere.light.v2",functions[13]),
    native::Provide("calculation","chart.u.v1",functions[14]),
    native::Provide("calculation","chart.v.v1",functions[15]),
    native::Provide("calculation","chart.bearing.v1",functions[16]),
    native::Provide("calculation","chart.distance.v1",functions[17]),
    native::Provide("calculation","chart.course.v1",functions[18]),
};
constexpr auto extension=native::Publish(WORLDLOOM_EXTENSION_ID,WORLDLOOM_EXTENSION_VERSION,capabilities);
} // namespace

WORLDLOOM_NATIVE_ENTRY const native::Exports* WORLDLOOM_NATIVE_CALL worldloom_extension_v1(
        const native::Imports* host) noexcept {
    return native::Compatible(host)?&extension:nullptr;
}
} // namespace worldloom::apps::computation
