// Numeric kernels for the motor-inhibited perception experiment.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#ifdef _WIN32
#define ENTRY extern "C" __declspec(dllexport)
#else
#define ENTRY extern "C"
#endif

ENTRY void sample_yuv420_rgb(int count, const int16_t* coordinates, const uint16_t* phase,
                             const uint8_t* y_plane, const uint8_t* cb_plane, const uint8_t* cr_plane,
                             int y_stride, int chroma_stride, int x0, int y0, int x1, int y1,
                             uint8_t* output) {
    // Match the full-range OpenCV conversion, clipping each RGB neighbour
    // before interpolation on OpenCV's 1/32 pixel coordinate grid.
    for (int i = 0; i < count; ++i) {
        const int x = coordinates[2*i] + x0;
        const int y = coordinates[2*i+1] + y0;
        const int u = phase[i] % 32;
        const int v = phase[i] / 32;
        std::array<int, 3> sums{};
        for (int dy = 0; dy <= 1; ++dy) {
            const int row = y+dy;
            if (row < y0 || row >= y1) continue;
            for (int dx = 0; dx <= 1; ++dx) {
                const int column = x+dx;
                const int weight = (dx ? u : 32-u)*(dy ? v : 32-v);
                if (weight == 0 || column < x0 || column >= x1) continue;
                const int chroma = (row/2)*chroma_stride+column/2;
                const int luma = y_plane[row*y_stride+column];
                const int cb = cb_plane[chroma]-128;
                const int cr = cr_plane[chroma]-128;
                const std::array<int, 3> rgb{
                    luma + ((22987*cr+8192)>>14),
                    luma + ((-5636*cb-11698*cr+8192)>>14),
                    luma + ((29049*cb+8192)>>14),
                };
                for (int channel = 0; channel < 3; ++channel) {
                    sums[channel] += weight*std::clamp(rgb[channel], 0, 255);
                }
            }
        }
        for (int channel = 0; channel < 3; ++channel) {
            output[3*i+channel] = static_cast<uint8_t>((sums[channel]+512)>>10);
        }
    }
}

namespace {
constexpr int side = 100;
constexpr int pixels = side*side;
constexpr double pi = 3.14159265358979323846;

double wrap(double yaw) {
    const double offset=std::fmod(yaw+pi,2*pi);
    return (offset<0. ? offset+2*pi : offset)-pi;
}

double quantile(const std::vector<double>& ordered, double p) {
    const double at = (ordered.size()-1)*p;
    const auto lo = static_cast<std::size_t>(at);
    const auto hi = static_cast<std::size_t>(std::ceil(at));
    const double part = at-lo, span = ordered[hi]-ordered[lo];
    return part < .5 ? ordered[lo]+part*span : ordered[hi]-(1-part)*span;
}

bool intersect_axis(double offset, double direction, double& enter, double& exit) {
    if (std::abs(direction) < 1e-10) return std::abs(offset) <= .025;
    const double a = (offset-.025)/direction, b = (offset+.025)/direction;
    enter = std::max(enter, std::min(a,b));
    exit = std::min(exit, std::max(a,b));
    return exit > enter;
}

template <std::size_t N> double median(std::array<double, N>& data, int count) {
    auto middle = data.begin()+count/2;
    std::nth_element(data.begin(), middle, data.begin()+count);
    return count%2 ? *middle : (*middle+*std::max_element(data.begin(), middle))/2.;
}
}

ENTRY void planar_predict(double* x, double* covariance, double dt, double variance, int turning) {
    double jac[6][6]={}, result[6], product[6][6]={}, next[6][6]={};
    for (int i=0; i<6; ++i) { jac[i][i]=1.; result[i]=x[i]; }
    for (int i=0; i<3; ++i) jac[i][i+3]=dt;
    const double vx=x[3], vy=x[4], rate=x[5];
    if (turning) {
        const double angle=rate*dt, c=std::cos(angle), s=std::sin(angle);
        const bool low=std::abs(rate)<1e-5;
        const double a=low ? dt : s/rate, b=low ? rate*dt*dt/2. : (1.-c)/rate;
        const double da=low ? -rate*dt*dt*dt/3. : (angle*c-s)/(rate*rate);
        const double db=low ? dt*dt/2. : (angle*s-(1.-c))/(rate*rate);
        result[0]+=a*vx-b*vy; result[1]+=b*vx+a*vy;
        result[3]=c*vx-s*vy; result[4]=s*vx+c*vy;
        jac[0][3]=a; jac[0][4]=-b; jac[1][3]=b; jac[1][4]=a;
        jac[0][5]=da*vx-db*vy; jac[1][5]=db*vx+da*vy;
        jac[3][3]=c; jac[3][4]=-s; jac[4][3]=s; jac[4][4]=c;
        jac[3][5]=-dt*result[4]; jac[4][5]=dt*result[3];
    } else {
        result[0]+=dt*vx; result[1]+=dt*vy;
    }
    result[2]=wrap(x[2]+rate*dt);
    for (int i=0; i<6; ++i)
        for (int j=0; j<6; ++j)
            for (int k=0; k<6; ++k) product[i][j]+=jac[i][k]*covariance[6*k+j];
    for (int i=0; i<6; ++i)
        for (int j=0; j<6; ++j)
            for (int k=0; k<6; ++k) next[i][j]+=product[i][k]*jac[j][k];
    for (int i=0; i<3; ++i) {
        const double noise=i==2 ? 25. : variance;
        next[i][i]+=noise*dt*dt*dt/3.;
        next[i][i+3]+=noise*dt*dt/2.;
        next[i+3][i]+=noise*dt*dt/2.;
        next[i+3][i+3]+=noise*dt;
    }
    std::copy_n(result,6,x);
    for (int i=0; i<6; ++i) std::copy_n(next[i],6,covariance+6*i);
}

ENTRY void planar_scalar_update(double* x, double* covariance, int axis, double measured, double variance) {
    double h[6]={}, cross[6]={}, predicted;
    if (axis<6) {
        h[axis]=1.; predicted=x[axis];
    } else {
        const double c=std::cos(x[2]), s=std::sin(x[2]);
        const double forward=c*x[3]+s*x[4], lateral=-s*x[3]+c*x[4];
        h[2]=axis==6 ? lateral : -forward;
        h[3]=axis==6 ? c : -s; h[4]=axis==6 ? s : c;
        predicted=axis==6 ? forward : lateral;
    }
    for (int i=0; i<6; ++i)
        for (int j=0; j<6; ++j) cross[i]+=covariance[6*i+j]*h[j];
    double innovation_variance=variance;
    for (int i=0; i<6; ++i) innovation_variance+=h[i]*cross[i];
    const double innovation=axis==2 ? wrap(measured-predicted) : measured-predicted;
    for (int i=0; i<6; ++i) {
        x[i]+=cross[i]/innovation_variance*innovation;
        for (int j=0; j<=i; ++j) {
            const double change=(cross[i]/innovation_variance*cross[j]+cross[j]/innovation_variance*cross[i])/2.;
            const double cell=(covariance[6*i+j]+covariance[6*j+i])/2.-change;
            covariance[6*i+j]=covariance[6*j+i]=cell;
        }
    }
    x[2]=wrap(x[2]);
}

ENTRY int fit_depth_floor(const uint8_t* codes, const double* u, const double* v, const double* depths,
                          double height, double pitch, double roll, uint8_t* selected, double* result) {
    constexpr int band = 14*side;
    struct Sample { double z, lateral, observed; };
    std::array<Sample, band> points;
    std::array<double, band> original, residual;
    int count=0;
    double u_min=1., u_max=-1., z_min=1., z_max=0.;
    for (int i=0; i<band; ++i) {
        const int code=codes[i];
        const double z=depths[code];
        selected[i]=code>0 && code<255 && z>.12 && z<.85
            && std::abs(height+z*(v[i]-pitch-roll*u[i]))<.014;
        if (!selected[i]) continue;
        points[count++]={z,z*u[i],z*v[i]+height};
        u_min=std::min(u_min,u[i]); u_max=std::max(u_max,u[i]);
        z_min=std::min(z_min,z); z_max=std::max(z_max,z);
    }
    if (count<80 || u_max-u_min<.60 || z_max-z_min<.10) return 0;
    double p=pitch, r=roll;
    for (int step=0; step<3; ++step) {
        double a=0., b=0., c=0., e=0., f=0.;
        for (int i=0; i<count; ++i) {
            const auto& [z,lateral,observed]=points[i];
            const double error=std::abs(observed-(z*p+lateral*r));
            if (!step) original[i]=error;
            const double weight=1./std::max(.003,error), wz=weight*z, wl=weight*lateral;
            a+=wz*z; b+=wz*lateral; c+=wl*lateral; e+=wz*observed; f+=wl*observed;
        }
        const double determinant=a*c-b*b;
        if (determinant<=std::numeric_limits<double>::epsilon()*a*c) return -1;
        p=(c*e-b*f)/determinant; r=(a*f-b*e)/determinant;
    }
    if (std::max(std::abs(p-pitch),std::abs(r-roll))>.024) return 0;
    int supported=0;
    for (int i=0; i<count; ++i) {
        const auto& [z,lateral,observed]=points[i];
        residual[i]=std::abs(observed-(z*p+lateral*r));
        supported+=residual[i]<.006;
    }
    if (supported<.70*count) return 0;
    const double fit_error=median(residual,count), nominal_error=median(original,count);
    if (fit_error>std::min(.0045,nominal_error)) return 0;
    result[0]=p; result[1]=r; result[2]=1000.*fit_error; result[3]=1000.*nominal_error;
    return count;
}

ENTRY void lidar_slots(int beams, const double* origins, const double* directions, const double* ranges,
                       int slots, const double* goals, const int* needed, const uint8_t* active,
                       double* centres, uint8_t* hits, uint8_t* clear) {
    std::vector<double> x(beams), y(beams), guards(beams);
    for (int i=0; i<beams; ++i) {
        x[i] = origins[i*2]+directions[i*2]*ranges[i];
        y[i] = origins[i*2+1]+directions[i*2+1]*ranges[i];
        guards[i] = .025*(std::abs(directions[i*2])+std::abs(directions[i*2+1]))+1e-10;
    }
    std::vector<int> close;
    close.reserve(beams);
    for (int slot=0; slot<slots; ++slot) {
        hits[slot] = clear[slot] = 0;
        if (!active[slot]) continue;
        const double gx = goals[slot*2], gy = goals[slot*2+1];
        close.clear();
        double sx=0., sy=0.;
        for (int i=0; i<beams; ++i) {
            const double dx = x[i]-gx, dy = y[i]-gy;
            if (dx*dx+dy*dy <= .09*.09) {
                close.push_back(i);
                sx += x[i]; sy += y[i];
            }
        }
        if (static_cast<int>(close.size()) >= needed[slot]) {
            const double cx = sx/close.size(), cy = sy/close.size();
            double variance = 0.;
            if (close.size() < 10) {
                for (int i : close) {
                    const double dx = x[i]-cx, dy = y[i]-cy;
                    variance += dx*dx+dy*dy;
                }
            }
            if (close.size() >= 10 || std::sqrt(variance/close.size()) <= .045) {
                centres[slot*2] = cx; centres[slot*2+1] = cy;
                hits[slot] = 1;
                continue;
            }
        }
        int beyond = 0;
        bool obstruction = false;
        for (int i=0; i<beams; ++i) {
            const double ux = directions[i*2], uy = directions[i*2+1];
            const double dx = gx-origins[i*2], dy = gy-origins[i*2+1];
            if (std::abs(dx*uy-dy*ux) > guards[i]) continue;
            double enter = -std::numeric_limits<double>::infinity();
            double exit = std::numeric_limits<double>::infinity();
            if (!intersect_axis(dx,ux,enter,exit) || !intersect_axis(dy,uy,enter,exit) || enter <= 0.) continue;
            const double distance = ranges[i];
            if (distance < enter-.040 || (distance >= enter-.030 && distance <= exit+.030)) {
                obstruction = true;
                break;
            }
            if (distance > exit+.075) ++beyond;
        }
        clear[slot] = !obstruction && beyond >= 2;
    }
}

ENTRY int lower_depth_face(const double* axial, const double* height, const uint8_t* area,
                           double expected, double fx, double* result, int* span, uint8_t* seed) {
    std::vector<int> lower, component, best;
    std::vector<double> sample, depths;
    int y0=side, y1=-1, x0=side, x1=-1;
    for (int i=0; i<pixels; ++i) {
        if (!area[i] || height[i] < .008 || height[i] > .052) continue;
        lower.push_back(i);
        depths.push_back(axial[i]);
        x0=std::min(x0,i%side); x1=std::max(x1,i%side);
        y0=std::min(y0,i/side); y1=std::max(y1,i/side);
    }
    if (lower.size() < 5 || x0==x1 || y0==y1) return 0;
    std::sort(depths.begin(), depths.end());
    const double lo = quantile(depths,.04), hi = quantile(depths,.96);
    const double step = .026+.035*expected, delta = (lo+step)-lo;
    const int bands = static_cast<int>(std::ceil((hi+.6*step-lo)/step));
    uint8_t open[pixels]{};
    double best_score=-std::numeric_limits<double>::infinity();
    for (int band=0; band<bands; ++band) {
        const double middle=lo+band*delta;
        for (int i : lower) open[i] = std::abs(axial[i]-middle) <= step;
        for (int first : lower) {
            if (!open[first]) continue;
            open[first]=0;
            component.clear(); component.push_back(first);
            int left=side,right=-1,top=side,bottom=-1;
            for (std::size_t next=0; next<component.size(); ++next) {
                const int i=component[next], x=i%side, y=i/side;
                left=std::min(left,x); right=std::max(right,x);
                top=std::min(top,y); bottom=std::max(bottom,y);
                for (int row=std::max(y0,y-1); row<=std::min(y1,y+1); ++row) {
                    for (int col=std::max(x0,x-1); col<=std::min(x1,x+1); ++col) {
                        const int neighbour=row*side+col;
                        if (!open[neighbour]) continue;
                        open[neighbour]=0;
                        component.push_back(neighbour);
                    }
                }
            }
            const int width=right-left+1, rows=bottom-top+1, n=static_cast<int>(component.size());
            if (n<5 || width<2 || rows<2 || n<.50*width*rows) continue;
            sample.clear();
            for (int i : component) sample.push_back(axial[i]);
            std::sort(sample.begin(), sample.end());
            const double depth=quantile(sample,.5), face_width=width*depth/fx;
            if (face_width < .015 || face_width > .105) continue;
            int clear=0, inspected=0;
            for (int y=top; y<=bottom; ++y) {
                for (int x=std::max(0,left-2); x<std::min(side,right+3); ++x) {
                    if (x>=left && x<=right) continue;
                    const double value=axial[y*side+x];
                    clear += value<=0. || value>=depth+.09;
                    ++inspected;
                }
            }
            const double separation=inspected ? static_cast<double>(clear)/inspected : 0.;
            const double score=std::min(1.,n/14.)*.47+.25*n/(width*rows)+.20*separation
                              -2.4*std::abs(face_width-.050)-.70*std::abs(depth-expected);
            if (score>best_score) {
                best_score=score; best=component;
                span[0]=left; span[1]=right+1; result[0]=score; result[1]=depth;
            }
        }
    }
    for (int i : best) seed[i]=1;
    return !best.empty();
}

ENTRY int depth_face_bands(const uint8_t* codes, const double* axial, const double* heights,
                           const double* vertical, const uint8_t* area, const uint8_t* seed,
                           int left, int right, double distance, double scale, double lens_height,
                           double focal_y, double* result) {
    const int width=right-left;
    const int pad=std::min(4,std::max(1,(width+3)/4));
    const int begin=std::max(0,left-pad), end=std::min(side,right+pad);
    int first_column[side], rows[side], row_count=0, anchor=-1;
    const auto eligible=[&](int i) {
        return area[i] && codes[i]>0 && codes[i]<255 && heights[i]>=.006 && heights[i]<=.180;
    };
    for (int row=0; row<side; ++row) {
        const int offset=row*side;
        int n=0;
        for (int x=begin; x<begin+width; ++x) n+=eligible(offset+x);
        double best=n-.05*std::abs(begin-left);
        int start=begin;
        for (int x=begin+1; x+width<=end; ++x) {
            n+=int(eligible(offset+x+width-1))-int(eligible(offset+x-1));
            const double score=n-.05*std::abs(x-left);
            if (score>best) { best=score; start=x; }
        }
        first_column[row]=start;
        bool adjacent=false;
        for (int x=start; x<start+width-1; ++x)
            if (eligible(offset+x) && eligible(offset+x+1)) { adjacent=true; break; }
        if (!adjacent) continue;
        if (anchor<0) {
            for (int x=begin; x<end; ++x)
                if (seed[offset+x]) { anchor=row_count; break; }
        }
        rows[row_count++]=row;
    }
    if (anchor<0) return 0;
    int lo=anchor, hi=anchor;
    while (lo>0 && rows[lo]-rows[lo-1]<=2) --lo;
    while (hi+1<row_count && rows[hi+1]-rows[hi]<=2) ++hi;
    while (lo<hi && rows[lo+1]-rows[lo]!=1) ++lo;
    if (lo==hi) return 0;
    const int top_row=rows[lo], bottom_row=rows[hi];
    std::array<double, side> sample;
    int count=0;
    for (int x=first_column[top_row]; x<first_column[top_row]+width; ++x) {
        const int i=top_row*side+x;
        if (eligible(i)) sample[count++]=lens_height+scale*vertical[i];
    }
    const double top=median(sample,count)+.5*scale/focal_y;
    int body_points=0, measured_tall=0, projected_tall=0;
    bool tall_column[side]={};
    int tall_left[side], tall_right[side];
    for (int row=0; row<side; ++row) {
        tall_left[row]=side; tall_right[row]=-1;
        int tall_in_row=0;
        for (int x=first_column[row]; x<first_column[row]+width; ++x) {
            const int i=row*side+x;
            const double projected=lens_height+scale*vertical[i];
            projected_tall+=projected>=.111 && projected<=.153;
            if (row<top_row || row>bottom_row || !eligible(i)) continue;
            ++body_points;
            if (heights[i]>=.111 && heights[i]<=.153) {
                ++measured_tall; ++tall_in_row;
                tall_column[x]=true;
            }
            tall_left[row]=std::min(tall_left[row],x);
            tall_right[row]=x;
        }
        if (tall_in_row<2) tall_right[row]=-1;
    }
    const auto tall_columns=std::count(tall_column,tall_column+side,true);
    const double coverage=std::min(1.,static_cast<double>(measured_tall)/std::max(1,projected_tall));
    double separation=0.;
    if (top>=.125 && top<=.171 && measured_tall>=3 && tall_columns>=2 && coverage>=.22) {
        int separated_rows=0;
        for (int row=top_row; row<=bottom_row; ++row) {
            const int l=tall_left[row], r=tall_right[row];
            if (r<0 || l==0 || r==side-1) continue;
            count=0;
            for (int x=l; x<=r; ++x) if (eligible(row*side+x)) sample[count++]=axial[row*side+x];
            const double depth=median(sample,count);
            const auto clears=[&](int x) {
                const int i=row*side+x;
                return codes[i]==0 || codes[i]==255 || axial[i]>=depth+.045+.025*depth;
            };
            double lhs=clears(l-1), rhs=clears(r+1);
            if (l>=2) lhs=(lhs+clears(l-2))*.5;
            if (r+2<side) rhs=(rhs+clears(r+2))*.5;
            separation+=std::min(lhs,rhs);
            ++separated_rows;
        }
        if (separated_rows) separation/=separated_rows;
    }
    const bool tall_supported=top>=.125 && top<=.171 && measured_tall>=3 && tall_columns>=2 &&
        separation>=.50 && (coverage>=.37 || (separation>=.90 && coverage>=.22 && top>=.128));
    const int level=(top>=.122 || tall_supported) ? 150 : top>=.075 ? 100 : 50;
    bool clear_columns[side]={}, measured_columns[side]={};
    int higher_column=-1;
    bool multiple_higher_columns=false;
    for (int row=0; row<side; ++row) {
        const int start=first_column[row];
        for (int x=begin; x<end; ++x) {
            const int i=row*side+x;
            const double projected=lens_height+scale*vertical[i];
            if (projected<top+.003 || projected>top+.060) continue;
            const bool in_width=x>=start && x<start+width;
            const bool in_face=in_width && eligible(i);
            if (in_face && heights[i]>=level/1000.+.025) {
                if (higher_column < 0) higher_column=x;
                else multiple_higher_columns |= higher_column!=x;
            }
            if (x<left || x>=right || projected>top+.044) continue;
            const bool body=in_face && row>=top_row && row<=bottom_row;
            const bool measured=codes[i]>0 && codes[i]<255 && !body && axial[i]-distance>=.090+.10*distance;
            measured_columns[x] |= measured;
            clear_columns[x] |= measured || codes[i]==255;
        }
    }
    result[0]=top; result[1]=level; result[2]=coverage; result[3]=separation;
    result[4]=body_points; result[5]=top_row; result[6]=tall_supported;
    result[7]=static_cast<double>(std::count(clear_columns+left,clear_columns+right,true));
    result[8]=static_cast<double>(std::count(measured_columns+left,measured_columns+right,true));
    // Keep nonzero as a veto for existing readers. A negative result confines the return to one column.
    result[9]=higher_column<0 ? 0 : multiple_higher_columns ? 1 : -1;
    return 1;
}
