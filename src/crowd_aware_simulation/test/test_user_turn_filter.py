#!/usr/bin/env python3
"""User-turn filter (input4 § φίλτρο στροφής ως προς τον χρήστη): offline unit test.

Takes userTurnState, userTurnAdmissible and safeRotation verbatim from the shared-controller
patch (they are added lines there), compiles them with a minimal stand-in class and checks
the rules, the signs and the closed-loop bound |psi| <= psi_max for a direct-pursuit ("leash")
and a path-following user. No ROS needed; needs g++.

usage: python3 test_user_turn_filter.py [path/to/bayesian_shared_control_safety_semantics.patch]
"""
import pathlib, subprocess, sys, tempfile

HERE = pathlib.Path(__file__).resolve()
PATCH = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parents[3] / 'patches/bayesian_shared_control_safety_semantics.patch'

def added_source(patch, filename):
    out, active = [], False
    for line in patch.read_text().splitlines():
        if line.startswith('+++ '):
            active = line.endswith(filename)
        elif active and line.startswith('+'):
            out.append(line[1:])
    return '\n'.join(out) + '\n'

def function(text, signature):
    i = text.index(signature)
    j = text.index('\n}\n', i) + 3
    return text[i:j]

PRELUDE = '#include <cmath>\n#include <algorithm>\n#include <cstdio>\n#include <limits>\n#include <vector>\n'
STRUCT = 'struct SharedController {\n  bool user_turn_filter_enabled_{true}; double user_psi_max_{12.0*M_PI/180}; bool allow_inplace_rotation_{false};\n  double max_angular_{0.8};\n  double last_robot_x_{0}, last_robot_y_{0}, last_robot_yaw_{0};\n  double ux_{-0.5}, uy_{0}; bool fresh_{true};\n  bool freshUserPosition(double& x,double& y) const { if(!fresh_) return false; x=ux_; y=uy_; return true; }\n  static bool userTurnState(double ux, double uy, double rx, double ry, double ryaw, double& d, double& psi);\n  bool userTurnAdmissible(double curvature, double d, double psi) const;\n  double safeRotation(double wz_user) const;\n};\n'
HARNESS = 'static int fails=0;\n#define CHECK(c,msg) do{ if(!(c)){ std::printf("FAIL: %s\\n",msg); ++fails;} else std::printf("ok:   %s\\n",msg);}while(0)\nint main(){\n  SharedController c; const double pm=c.user_psi_max_; double d,psi;\n  // geometry and sign\n  CHECK(SharedController::userTurnState(-0.5,0,0,0,0,d,psi) && std::fabs(d-0.5)<1e-12 && std::fabs(psi)<1e-12, "user straight behind: d=0.5, psi=0");\n  SharedController::userTurnState(-0.5,0,0,0,0.3,d,psi); CHECK(std::fabs(psi-0.3)<1e-12, "robot yawed left 0.3: psi=+0.3");\n  SharedController::userTurnState(-0.5,0.5,0,0,0,d,psi); CHECK(psi>0 && std::fabs(psi-M_PI/4)<1e-12, "user behind-left: psi=+45deg (robot points left of user->robot line)");\n  SharedController::userTurnState(0,0,0,0,1.0,d,psi); CHECK(d==1e-3 && psi==0.0, "user at axle: d floored, psi 0");\n  CHECK(!SharedController::userTurnState(NAN,0,0,0,0,d,psi), "NaN user -> not finite");\n  // rule 1 cap\n  double cap=std::sin(pm)/0.5;\n  CHECK(c.userTurnAdmissible(cap*0.999,0.5,0) && !c.userTurnAdmissible(cap*1.001,0.5,0), "rule 1: cap sin(psi_max)/d, left");\n  CHECK(c.userTurnAdmissible(-cap*0.999,0.5,0) && !c.userTurnAdmissible(-cap*1.001,0.5,0), "rule 1: cap, right");\n  CHECK(c.userTurnAdmissible(0.0,0.5,0), "straight always ok within bound");\n  // rule 2\n  CHECK(!c.userTurnAdmissible(0.1,0.5,pm+0.01) && c.userTurnAdmissible(-0.1,0.5,pm+0.01) && c.userTurnAdmissible(0.0,0.5,pm+0.01), "rule 2: beyond psi_max only k*psi<=0");\n  CHECK(c.userTurnAdmissible(0.1,0.5,pm-0.01), "inside psi_max: turning further allowed (within cap)");\n  CHECK(!c.userTurnAdmissible(NAN,0.5,0), "NaN curvature rejected");\n  // safeRotation rule 3 (robot at origin yaw 0, user 0.5 behind)\n  CHECK(c.safeRotation(0.5)==0.5, "rule 3: small rotation from aligned allowed");\n  c.last_robot_yaw_=pm-0.01; CHECK(c.safeRotation(0.8)==0.0, "rule 3: rotation crossing psi_max refused");\n  CHECK(c.safeRotation(-0.8)==-0.8, "rule 3: realignment allowed");\n  c.last_robot_yaw_=M_PI/2; CHECK(c.safeRotation(0.8)==0.0 && c.safeRotation(-0.8)==-0.8, "rule 3: at 90deg only back");\n  c.fresh_=false; CHECK(c.safeRotation(-0.8)==0.0, "rule 3: stale user -> no rotation");\n  c.fresh_=true; c.user_turn_filter_enabled_=false; c.allow_inplace_rotation_=true; CHECK(c.safeRotation(2.0)==0.8, "filter off + allow: upstream clamp");\n  c.allow_inplace_rotation_=false; CHECK(c.safeRotation(0.5)==0.0, "filter off + no allow: 0");\n  CHECK(c.userTurnAdmissible(100,0.01,3), "filter off: everything admissible");\n  // closed loop: robot on arc with k = admissible max each step, follower = pursuit (leash) and path follower\n  for (double d0 : {0.3,0.5,1.2}) for (int mode=0; mode<2; ++mode) {\n    SharedController f; double x=0,y=0,th=0, ux=-d0, uy=0, v=0.3, dt=0.01, maxpsi=0; \n    std::vector<double> hx,hy; \n    for (int i=0;i<4000;++i){\n      double dd,ps; SharedController::userTurnState(ux,uy,x,y,th,dd,ps); maxpsi=std::max(maxpsi,std::fabs(ps));\n      // robot wants hard left turn (k=4); take the largest admissible curvature\n      double k=4.0; while(k>0 && !f.userTurnAdmissible(k,dd,ps)) k-=0.001; if(k<0)k=0;\n      th+=v*k*dt; x+=v*std::cos(th)*dt; y+=v*std::sin(th)*dt; hx.push_back(x); hy.push_back(y);\n      if(mode==0){ double ex=x-ux, ey=y-uy, r=std::hypot(ex,ey); if(r>d0){ux+=ex*(r-d0)/r; uy+=ey*(r-d0)/r;} }\n      else { // follow the robot trail at arc length d0 behind\n        double acc=0; size_t j=hx.size()-1; while(j>0 && acc<d0){ acc+=std::hypot(hx[j]-hx[j-1],hy[j]-hy[j-1]); --j; }\n        if(acc>=d0){ux=hx[j];uy=hy[j];} }\n    }\n    char m[160]; std::snprintf(m,160,"closed loop d=%.1f %s: max|psi|=%.2f deg <= %.1f",d0,mode?"path-follow":"leash",maxpsi*180/M_PI,pm*180/M_PI);\n    CHECK(maxpsi<=pm+1e-3,m);\n  }\n\n  // stress: stationary user, user walking sideways, user lagging (slower)\n  for (int mode=0; mode<3; ++mode) for (double d0 : {0.3,0.8}) {\n    SharedController f; double x=0,y=0,th=0, ux=-d0, uy=0, v=0.3, dt=0.01, maxpsi=0;\n    for (int i=0;i<3000;++i){\n      double dd,ps; SharedController::userTurnState(ux,uy,x,y,th,dd,ps); maxpsi=std::max(maxpsi,std::fabs(ps));\n      double k=4.0; while(k>-4.0 && !f.userTurnAdmissible(k,dd,ps)) k-=0.001;\n      th+=v*k*dt; x+=v*std::cos(th)*dt; y+=v*std::sin(th)*dt;\n      if(mode==1) uy-=0.2*dt;               // user drifts to the right at 0.2 m/s\n      if(mode==2){ double ex=x-ux, ey=y-uy, r=std::hypot(ex,ey); double step=std::min(0.2*dt, std::max(0.0,r-d0)); ux+=ex/r*step; uy+=ey/r*step; } // slower leash\n    }\n    char m[160]; std::snprintf(m,160,"stress %s d0=%.1f: max|psi|=%.2f deg",mode==0?"stationary user":mode==1?"user drifting right":"slow leash",d0,maxpsi*180/M_PI);\n    std::printf("info: %s\\n",m);\n  }\n  std::printf("%s (%d failures)\\n", fails?"FAILED":"ALL PASSED", fails); return fails;\n}\n'

def main():
    text = added_source(PATCH, 'src/shared_controller.cpp')
    body = ''.join(function(text, s) for s in (
        'bool SharedController::userTurnState(',
        'bool SharedController::userTurnAdmissible(',
        'double SharedController::safeRotation('))
    with tempfile.TemporaryDirectory() as tmp:
        cpp, exe = pathlib.Path(tmp, 't.cpp'), pathlib.Path(tmp, 't')
        cpp.write_text(PRELUDE + STRUCT + chr(10) + body + HARNESS)
        subprocess.run(['g++', '-std=c++17', '-O2', '-Wall', '-Wextra', '-Werror', '-o', str(exe), str(cpp)], check=True)
        return subprocess.run([str(exe)]).returncode

if __name__ == '__main__':
    sys.exit(main())
