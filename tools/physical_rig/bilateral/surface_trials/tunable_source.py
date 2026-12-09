"""Install an opt-in, stopped-only tunable study profile into an isolated copy of the archived margin node."""
from pathlib import Path
from lower_model import edit_file


def install(source):
    source = Path(source)
    header = source/'include/dm_motor_bilateral_control/ordinary_k20_research_profile.hpp'
    edit_file(header, [
        ('inline bool selected(const std::string & p)', 'inline constexpr const char * tunable_profile = "surface_tunable_v1";\ninline bool selected(const std::string & p)'),
        ('(p=="continuous_shelf_v1" || p=="continuous_margin064_v1")', '(p=="continuous_shelf_v1" || p=="continuous_margin064_v1" || p==tunable_profile)'),
        ('const bool margin=profile=="continuous_margin064_v1";','''const bool tunable = profile==tunable_profile;
  const bool margin = profile=="continuous_margin064_v1" || tunable;
  const double B=settings.local_damping, D=settings.coupling_damping;
  if (tunable && (!std::isfinite(B) || !std::isfinite(D) || B<.25 || B>1.5 || D<0. || D>.35))
    throw std::invalid_argument("Surface profile requires local_damping 0.25..1.5 and coupling_damping 0..0.35 Nm s/rad");'''),
        ('settings.stiffness != k || settings.coupling_damping != 0. || settings.local_damping != 1. ||',
         'settings.stiffness != k || (!tunable && (D != 0. || B != 1.)) ||'),
        ('native_gains(settings).kd != 1.', 'native_gains(settings).kd != (tunable ? 2.*D+B : 1.)')])
    node = source/'src/bilateral_control_node.cpp'
    edit_file(node, [
        ('settings_.research_margin_064 = research_profile_=="continuous_margin064_v1";',
         'settings_.research_margin_064 = research_profile_=="continuous_margin064_v1" || research_profile_==ordinary_k20_research::tunable_profile;'),
        ('    if (research_t7_ || research_ordinary_k20_) {\n      t7_shape_', '''    if (research_t7_ || research_ordinary_k20_) {
      auto shape_descriptor=fixed;
      shape_descriptor.read_only = research_profile_!=ordinary_k20_research::tunable_profile;
      t7_shape_'''),
        ('config.get<double>(prefix + "spring_high_frequency_ratio") : 1., fixed),\n        declare_parameter',
         'config.get<double>(prefix + "spring_high_frequency_ratio") : 1., shape_descriptor),\n        declare_parameter'),
        ('config.get<double>(prefix + "spring_transition_time") : .04, fixed),\n        declare_parameter',
         'config.get<double>(prefix + "spring_transition_time") : .04, shape_descriptor),\n        declare_parameter'),
        ('          auto fields = settings_fields(candidate);','''          auto fields = settings_fields(candidate);
          const bool tune=research_profile_==ordinary_k20_research::tunable_profile;
          auto shape=t7_shape_;'''),
        ('            if (name == "direction") {','''            if (tune && name=="spring_high_frequency_ratio") {shape.ratio=value.as_double();}
            else if (tune && name=="spring_transition_time") {shape.transition_time=value.as_double();}
            else if (name == "direction") {'''),
        ('          validate_settings(candidate);\n          settings_ = candidate;', '''          if (tune) {
            // Validate the entire requested transaction before changing any controller state.
            ordinary_k20_research::validate_requested(candidate,shape,rate_,research_profile_);
            auto spring=SpringResponse::selected_range(candidate.stiffness,true);
            validate_settings(candidate,&shape,&spring);
            t7_shape_=shape; spring_response_=std::move(spring);
          } else {validate_settings(candidate);}
          settings_ = candidate;'''),
        ('void validate_settings(const Settings & value) const\n  {','''void validate_settings(const Settings & value, const t7_research::Shape * candidate_shape=nullptr,
    const SpringResponse * candidate_spring=nullptr) const
  {
    const auto & shape=candidate_shape ? *candidate_shape : t7_shape_;
    const auto * response=candidate_spring ? candidate_spring : (spring_response_ ? &*spring_response_ : nullptr);'''),
        ('ordinary_k20_research::validate_requested(value, t7_shape_, rate_, research_profile_);\n      if (!spring_response_ || spring_response_->enabled() != (t7_shape_.ratio!=1.) ||\n        spring_response_->parallel_enabled() || spring_response_->two_tap_position() ||',
         'ordinary_k20_research::validate_requested(value, shape, rate_, research_profile_);\n      if (!response || response->enabled() != (shape.ratio!=1.) || response->ratio()!=shape.ratio || response->transition_time()!=shape.transition_time ||\n        response->parallel_enabled() || response->two_tap_position() ||'),
        ('if (spring_response_) {\n      spring_response_->validate_configuration(value,','if (response) {\n      response->validate_configuration(value,'),
        ('(settings_.research_margin_064 ? " avg2=0 prepublication_native_limit=0.8; margin064 native_P=0 native_D=1 requested_velocity=0"',
         '''(research_profile_==ordinary_k20_research::tunable_profile ?
          " avg2=0 prepublication_native_limit=0.8; margin064 native_P=0 native_D="+std::to_string(native_gains(settings_).kd)+
          " local_B="+std::to_string(settings_.local_damping)+" coupling_D="+std::to_string(settings_.coupling_damping) :
          settings_.research_margin_064 ? " avg2=0 prepublication_native_limit=0.8; margin064 native_P=0 native_D=1 requested_velocity=0"''')])
