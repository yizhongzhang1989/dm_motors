#include "test_tunable_extra_support.hpp"
#include "motion_conditioned_free_targets.hpp"
int main() {
  using namespace surface_research;
  size_t checked=0, differences=0, frozen=0;
  for(double k : {20.,200.,1000.}) for(int direction : {-1,1}) {
    auto s=setting(k,1.,.35);s.direction=direction;s.research_free_slave_damping=true;
    std::array<AxisLimits,2> limits{};for(auto &l:limits)l.mapping.v=50.;
    const std::array<double,2> origins{{0.,0.}};
    KnownFreeFollower baseline(-1.,1.,false,40.,FreeVelocityReference::Leader);
    auto disabled=baseline,candidate=baseline;
    MotionConditionedErrorBias unused,bias;
    for(int i=0;i<=700;++i) {
      const double time=1.+i*.002, a=.02*i*.002;
      // First learn, then offer an error that reaches the complete B budget.
      const double error=i<300?.003:.05;
      const double b=direction*(a-error);
      std::array<Sample,2> latest{{{time,a,.02,0.,uint64_t(i+1)},
                                 {time,b,direction*.02,0.,uint64_t(i+1)}}};
      CommonTimePositions common;common.time=time;common.position={a,b};
      std::array<double,2> velocity{{.02,direction*.02}};
      auto desired=shared_reference_targets(latest,origins,s);
      auto original=known_free_targets(baseline,desired,latest,limits,s,1.,{},common,
                                      origins,velocity,true,true,.1);
      auto off=motion_conditioned_free_targets(disabled,unused,false,desired,latest,
          limits,s,1.,{},common,origins,velocity,true,true,.1);
      auto on=motion_conditioned_free_targets(candidate,bias,true,desired,latest,
          limits,s,1.,{},common,origins,velocity,true,true,.1);
      for(unsigned axis=0;axis<2;++axis)
        assert(dm_motor::mit_frame(axis+1,original.targets[axis],limits[axis].mapping).data==
               dm_motor::mit_frame(axis+1,off.output.targets[axis],limits[axis].mapping).data);
      assert(dm_motor::mit_frame(1,original.targets[0],limits[0].mapping).data==
             dm_motor::mit_frame(1,on.output.targets[0],limits[0].mapping).data);
      differences+=original.targets[1].t!=on.output.targets[1].t;
      frozen+=on.integration_frozen;
      assert(std::abs(on.output.estimated_torque[1])+20./4095.<=.64+1e-12);
      ++checked;
    }
    assert(bias.step().memory*direction>0.);
    // Full contact must have exactly the original pair, with learned state gone.
    const double time=2.402;
    std::array<Sample,2> latest{{{time,.99,0.,0.,702},{time,direction*.99,0.,0.,702}}};
    CommonTimePositions common;common.time=time;common.position={.99,direction*.99};
    auto desired=shared_reference_targets(latest,origins,s);
    auto original=known_free_targets(baseline,desired,latest,limits,s,1.,{},common,
                                    origins,{0.,0.},true,true,.1);
    auto on=motion_conditioned_free_targets(candidate,bias,true,desired,latest,
        limits,s,1.,{},common,origins,{0.,0.},true,true,.1);
    for(unsigned axis=0;axis<2;++axis)
      assert(dm_motor::mit_frame(axis+1,original.targets[axis],limits[axis].mapping).data==
             dm_motor::mit_frame(axis+1,on.output.targets[axis],limits[axis].mapping).data);
    near(bias.step().memory,0.);
  }
  assert(differences>100 && frozen>0);
  std::cout<<"{\"pairs\":"<<checked<<",\"changed_B\":"<<differences
           <<",\"antiwindup_events\":"<<frozen<<",\"A_and_default_unchanged\":true}\n";
}
