--------------------------------------------------------
-- Sections
--  ==> Segments
--------------------------------------------------------

   @{0}@********.setScriptVar[requires_turning_radius_bounds, force].nil

   DEFINE
      large_number := 10000;

   @{
      section_[sec]_segment_@{SEGMENTS}@.eval[0]_pos_begin := section_[sec]_segment_@{SEGMENTS - 1}@.eval[0]_pos_begin + large_number; -- Helper variable to make below loop simpler.
   }@*.for[[sec], 0, @{SECTIONS - 1}@.eval]


   @{

   @{
   @{section_[sec]_lane_[lane]_availability_from_segment_@{SEGMENTS}@**.eval[0]}@*.scalingVariable[distance] := 0;          -- Helper variable to make below loop simpler.
   
   @{@{section_[sec]_lane_[lane]_availability_from_segment_[seg]}@*.scalingVariable[distance] := case
      section_[sec]_segment_[seg]_min_lane <= [lane] & section_[sec]_segment_[seg]_max_lane >= [lane] : section_[sec]_lane_[lane]_availability_from_segment_@{[seg] + 1}@.eval[0] + section_[sec]_segment_@{[seg] + 1}@.eval[0]_pos_begin - section_[sec]_segment_[seg]_pos_begin;
      TRUE: 0;
   esac;
   }@**.for[[seg], 0, @{SEGMENTS - 1}@.eval]
   }@****.for[[sec], 0, @{SECTIONS - 1}@.eval]

   @{ego.lane_[lane]_availability}@*.scalingVariable[distance] :=
   case
   @{
      ego.on_section = [sec]:  
         case
            @{ego.abs_pos >= section_[sec]_segment_[seg]_pos_begin : section_[sec]_lane_[lane]_availability_from_segment_[seg] + section_[sec]_segment_[seg]_pos_begin - ego.abs_pos;
            }@.for[[seg], @{SEGMENTS - 1}@.eval, 0, -1]TRUE: 0;
         esac;
   }@**.for[[sec], 0, @{SECTIONS - 1}@.eval]
   esac;
   }@***.for[[lane], 0, @{NUM_TECHNICAL_LANES - 1}@.eval].if[@{!REACHABILITY_ONLY}@.eval] -- ego.abs_pos-based lane availability; not needed (and would dangle) in reachability mode.

   @{
INIT 0 = @{section_[sec]_segment_0_pos_begin}@*.scalingVariable[distance];
INIT section_[sec]_segment_@{SEGMENTS - 1}@.eval[0]_pos_begin < section_[sec]_end | section_[sec]_segment_@{SEGMENTS - 1}@.eval[0]_pos_begin = 0;
@{
INIT section_[sec]_segment_[num]_pos_begin + @{SEGMENTSMINLENGTH}@.distanceWorldToEnvModelConst < section_[sec]_segment_@{[num] + 1}@.eval[0]_pos_begin;
INIT abs(section_[sec]_segment_[num]_min_lane - section_[sec]_segment_@{[num] + 1}@.eval[0]_min_lane) <= 1;
INIT abs(section_[sec]_segment_[num]_max_lane - section_[sec]_segment_@{[num] + 1}@.eval[0]_max_lane) <= 1;
}@**.for[[num], 0, @{SEGMENTS - 2}@.eval]

@{
INIT section_[sec]_segment_[num]_max_lane >= section_[sec]_segment_[num]_min_lane;
INIT section_[sec]_segment_[num]_min_lane >= 0;
INIT section_[sec]_segment_[num]_max_lane <= @{(NUM_TECHNICAL_LANES - 1)}@.eval[0];
}@.for[[num], 0, @{SEGMENTS - 1}@.eval]

-- Special treatment for UCD, but only to achieve exact same results as in "driving by disproof." TODO: Just delete!
@{
  INIT section_[sec]_segment_0_min_lane = 0 & section_[sec]_segment_0_max_lane = @{(NUM_TECHNICAL_LANES - 1)}@.eval[0]; -- Make sure we always have a drivable lane at the start. TODO: Make flexible.
}@.if[@{UCD}@.eval]

@{
@{
INIT section_[sec]_segment_[num]_max_lane >= section_[sec]_segment_[num]_min_lane;
}@.for[[num], 0, @{SEGMENTS - 1}@.eval]
}@.if[@{!UCD}@.eval]
-- EO Special treatment for UCD, but only to achieve exact same results as in "driving by disproof." TODO: Just delete!

}@***.for[[sec], 0, @{SECTIONS - 1}@.eval]


--------------------------------------------------------
--  <== EO Segments
--------------------------------------------------------


   -- LOOP [sec] OVER 0..SECTIONS - 1
   @{ 
      FROZENVAR
      @{
         @{section_[sec].source.x}@*.scalingVariable[geometry] : @{@(@{@{fixed_section_source_x_[sec]}@.scriptVar}@.geometryWorldToEnvModelConst .. @{@{fixed_section_source_x_[sec]}@.scriptVar}@.geometryWorldToEnvModelConst)@@(integer)@}@*.if[@{is_section_[sec]_fixed}@.scriptVar];
         @{section_[sec].source.y}@*.scalingVariable[geometry] : @{@(@{@{fixed_section_source_y_[sec]}@.scriptVar}@.geometryWorldToEnvModelConst .. @{@{fixed_section_source_y_[sec]}@.scriptVar}@.geometryWorldToEnvModelConst)@@(integer)@}@*.if[@{is_section_[sec]_fixed}@.scriptVar];
         section_[sec].angle_raw : @{@(@{@{fixed_section_angle_[sec]}@.scriptVar / ANGLEGRANULARITY }@.eval[0] .. @{@{fixed_section_angle_[sec]}@.scriptVar / ANGLEGRANULARITY }@.eval[0])@@(0 .. @{ trunc(359 / ANGLEGRANULARITY) }@.eval[0])@}@*.if[@{is_section_[sec]_fixed}@.scriptVar];
      }@******.if[@{MODEL_INTERSECTION_GEOMETRY}@.eval] @{ Optionally remove everything geometry-related. }@**********.nil

         @{
-- Special treatment for UCD, but only to achieve exact same results as in "driving by disproof." TODO: Just undo!
         @{
            @(
            section_[sec]_segment_[seg]_min_lane : integer;
            section_[sec]_segment_[seg]_max_lane : integer;
            )@
            @(
            section_[sec]_segment_[seg]_min_lane : 0 .. @{NUM_TECHNICAL_LANES - 1}@.eval[0];
            section_[sec]_segment_[seg]_max_lane : 0 .. @{NUM_TECHNICAL_LANES - 1}@.eval[0];
            )@
         }@.if[@{UCD}@.eval]
-- EO Special treatment for UCD, but only to achieve exact same results as in "driving by disproof." TODO: Just undo!

            @{section_[sec]_segment_[seg]_pos_begin}@*.scalingVariable[distance] : integer;
         }@**.for[[seg], 0, @{SEGMENTS - 1}@.eval]
		
      @{
         @this_section_min_length = SECTIONSMINLENGTH;
         @this_section_max_length = SECTIONSMAXLENGTH;
         if (ALLOW_ZEROLENGTH_SECTIONS) {
            @this_section_min_length = 0;
         }
         if (@{is_section_[sec]_fixed}@.scriptVar) {
            @this_section_min_length = @{fixed_section_length_[sec]}@.scriptVar[-1];
            @this_section_max_length = @{fixed_section_length_[sec]}@.scriptVar[-1];
         }
      }@.eval.nil

        	 @{section_[sec]_end}@*.scalingVariable[distance] : @{this_section_min_length}@.distanceWorldToEnvModelConst .. @{this_section_max_length}@.distanceWorldToEnvModelConst; -- This is essentially the length of the section.

      @{
         @{
            @(FROZENVAR outgoing_connection_[con]_of_section_[sec] : @{fixed_section_connector_[sec]}@.scriptVar.at[[con]] .. @{fixed_section_connector_[sec]}@.scriptVar.at[[con]];)@
            @(
               FROZENVAR outgoing_connection_[con]_of_section_[sec] : -1 .. @{SECTIONS - 1}@.eval[0];
               INIT outgoing_connection_[con]_of_section_[sec] != [sec]; -- Do not connect to self.
               @{
                  INIT outgoing_connection_[con]_of_section_[sec] = -1 -> outgoing_connection_@{[con] + 1}@.eval[0]_of_section_[sec] = -1;
               }@***.if[@{[con] < MAXOUTGOINGCONNECTIONS -1}@.eval] -- Reduce topological permutations
            )@
         }@*.if[@{is_connection_[con]_from_section_[sec]_fixed}@.scriptVar]         
      }@****.for[[con], 0, @{MAXOUTGOINGCONNECTIONS - 1}@.eval] -- Several elements can be equal, so we have at least 1 and at most @{MAXOUTGOINGCONNECTIONS}@.eval[0] outgoing connections.

      @{
      INIT section_[sec]_end = 0                               -- Allow straight sections with zero length.
         | section_[sec]_end >= @{SECTIONSMINLENGTH}@.distanceWorldToEnvModelConst;
      }@******.if[@{ALLOW_ZEROLENGTH_SECTIONS}@.eval]

      @{
      DEFINE
         section_[sec].angle := section_[sec].angle_raw * @{ANGLEGRANULARITY}@.eval[0];

			@{
				@(
					-- Fixed sin/cos times 100, since section [sec] is fixed.
					sin_of_section_[sec]_angle := @{ sin(@{fixed_section_angle_[sec]}@.scriptVar / 360 * 2 * 3.1415) * 100 }@.eval[0];
					cos_of_section_[sec]_angle := @{ cos(@{fixed_section_angle_[sec]}@.scriptVar / 360 * 2 * 3.1415) * 100 }@.eval[0];
               -- @{@{fixed_section_source_x_[sec]}@*.scriptVar + @{fixed_section_length_[sec]}@*.scriptVar * cos(@{fixed_section_angle_[sec]}@*.scriptVar / 360 * 2 * 3.1415)}@*.eval.setScriptVar[sec_[sec]_drain_x_fixed]
               -- @{@{fixed_section_source_y_[sec]}@*.scriptVar + @{fixed_section_length_[sec]}@*.scriptVar * sin(@{fixed_section_angle_[sec]}@*.scriptVar / 360 * 2 * 3.1415)}@*.eval.setScriptVar[sec_[sec]_drain_y_fixed]
				)@
				@(
					-- Lookup table to speed-up non-linear calculations (sin times 100)
					sin_of_section_[sec]_angle := case
						@{
							section_[sec].angle = [x] : @{ sin([x] / 360 * 2 * 3.1415) * 100 }@.eval[0];
						}@*.for[[x], 0, 359, @{ANGLEGRANULARITY}@.eval]
					esac;

					-- Lookup table to speed-up non-linear calculations (cos times 100)
					cos_of_section_[sec]_angle := case
						@{
							section_[sec].angle = [x] : @{ cos([x] / 360 * 2 * 3.1415) * 100 }@.eval[0];
						}@*.for[[x], 0, 359, @{ANGLEGRANULARITY}@.eval]
					esac;
				)@
			}@**.if[@{is_section_[sec]_fixed}@.scriptVar]


         @{section_[sec].drain.x}@*.scalingVariable[geometry] := @{
            @(@{sec_[sec]_drain_x_fixed}@.scriptVar.geometryWorldToEnvModelConst)@
            @(section_[sec].source.x + (section_[sec]_end * cos_of_section_[sec]_angle * @{GEOMETRYSCALING * 1000}@.eval[0]) / @{DISTANCESCALING * 100000}@.eval[0])@
            }@*.if[@{is_section_[sec]_fixed}@.scriptVar];

         @{section_[sec].drain.y}@*.scalingVariable[geometry] := @{
            @(@{sec_[sec]_drain_y_fixed}@.scriptVar.geometryWorldToEnvModelConst)@
            @(section_[sec].source.y + (section_[sec]_end * sin_of_section_[sec]_angle * @{GEOMETRYSCALING * 1000}@.eval[0]) / @{DISTANCESCALING * 100000}@.eval[0])@
            }@*.if[@{is_section_[sec]_fixed}@.scriptVar];
         
         @{
            @{
               @{
                  FROZENVAR @{dist_[con]_of_section_[sec]_to_[sec2]}@*.scalingVariable[geometry] : 
                  @{
                     @(
                        @{
                        @( 
                           @{ sqrt(
                           (@{sec_[sec]_drain_x_fixed}@.scriptVar - @{fixed_section_source_x_[sec2]}@.scriptVar)**2 
                         + (@{sec_[sec]_drain_y_fixed}@.scriptVar - @{fixed_section_source_y_[sec2]}@.scriptVar)**2) * GEOMETRYSCALING }@.eval[0].setScriptVar[connection_distance_sec_[sec]_to_sec_[sec2]_fixed, force].nil
                            @{connection_distance_sec_[sec]_to_sec_[sec2]_fixed}@.scriptVar
                            .. 
                            @{connection_distance_sec_[sec]_to_sec_[sec2]_fixed}@.scriptVar; -- Precalculated distance since all is fixed. Stored in connection_distance_sec_[sec]_to_sec_[sec2]_fixed. TODO: Note that possibly >1 connections might have the same target section, we choose the last one then.
                        )@
                        @( 
                           -1 .. -1; -- Connection [con] of section [sec] is @{fixed_section_connector_[sec]}@.scriptVar.at[[con]], which is NOT [sec2]. 
                        )@
                        }@.if[@{@{fixed_section_connector_[sec]}@.scriptVar.at[[con]] == [sec2]}@.eval]
                     )@
                     @(
                        @{MINDISTCONNECTIONS}@.geometryWorldToEnvModelConst .. @{MAXDISTCONNECTIONS}@.geometryWorldToEnvModelConst; -- "Classic" case, no implications from fixed variables.

                        INIT outgoing_connection_[con]_of_section_[sec] = [sec2] -> (
                              (section_[sec2].source.x = section_[sec].drain.x + (dist_[con]_of_section_[sec]_to_[sec2] * (cos_of_section_[sec]_angle + cos_of_section_[sec2]_angle)) / 100)
                              & (section_[sec2].source.y = section_[sec].drain.y + (dist_[con]_of_section_[sec]_to_[sec2] * (sin_of_section_[sec]_angle + sin_of_section_[sec2]_angle)) / 100)
                        );
                     )@
                  }@*.if[@{ @{is_section_[sec]_fixed}@.scriptVar && @{is_section_[sec2]_fixed}@.scriptVar && @{is_connection_[con]_from_section_[sec]_fixed}@.scriptVar }@.eval]
               }@**.if[@{ [sec] != [sec2] }@.eval]
            }@***.for[[sec2], 0, @{SECTIONS - 1}@.eval]
         }@****.for[[con], 0, @{MAXOUTGOINGCONNECTIONS-1}@.eval] -- Several elements can be equal, so we have at least 1 and at most @{MAXOUTGOINGCONNECTIONS}@.eval[0] outgoing connections.

         @{
            INIT @{ vec(section_[sec].source.x; section_[sec].source.y) }@.syntacticMaxCoordDistance[ vec(section_[sec2].source.x; section_[sec2].source.y) ] 
               >= @{MAXDISTENDPOINTS}@.geometryWorldToEnvModelConst; -- Use only farther away coordinate as lower bound.
            INIT @{ vec(section_[sec].source.x; section_[sec].source.y) }@.syntacticMaxCoordDistance[ vec(section_[sec2].drain.x; section_[sec2].drain.y) ] 
               >= @{MAXDISTENDPOINTS}@.geometryWorldToEnvModelConst; -- Use only farther away coordinate as lower bound.
            INIT @{ vec(section_[sec].drain.x; section_[sec].drain.y) }@.syntacticMaxCoordDistance[ vec(section_[sec2].source.x; section_[sec2].source.y) ] 
               >= @{MAXDISTENDPOINTS}@.geometryWorldToEnvModelConst; -- Use only farther away coordinate as lower bound.
         }@*.for[[sec2], 0, @{[sec]}@.sub[1]]

         @{
            @{
            DEFINE

               @{
               @(
                  -- @{@temp = @{fixed_section_angle_[sec2]}@.scriptVar - @{fixed_section_angle_[sec]}@.scriptVar; if (temp < 0) { @temp = temp + 360; } if (temp >= 360) { @temp = temp - 360; }; temp}@.eval.setScriptVar[angle_from_sec_[sec]_to_sec_[sec2]_fixed]
                  -- connection_distance_sec_[sec]_to_sec_[sec2]_fixed = @{connection_distance_sec_[sec]_to_sec_[sec2]_fixed}@.scriptVar
                  -- TODO: might do even better if separating between fixed angle and additionally also fixed connection
                  @{-- Note: section [sec2] is NO successor of section [sec]. We need the variable anyway, but set it to an arbitrary value.}@.if[@{is_section_[sec2]_certainly_no_successor_of_section_[sec]}@.scriptVar]

                  @{ The simulation (highway-env, y axis pointing down) draws technical lane k at the lateral coordinate lat_max - lane_width * k, which on a curve is the opposite side to the lane the native function measures for k (it offsets lane NUM_TECHNICAL_LANES - 1 - k, like the road graph painter). Passing the mirrored index makes the constant of lane k the length of the lane on which the simulation, the input mapping and the trace extraction place the car. }@**********.nil
                  @{
                     @{arclength_from_sec_[sec]_to_sec_[sec2]_on_lane_[lane]}@*.scalingVariable[distance] := @{@{@{NUM_TECHNICAL_LANES - 1 - [lane]}@.eval[0]}@.arclengthCubicBezierFromEndPoints[
                        @{fixed_section_source_x_[sec]}@.scriptVar, @{fixed_section_source_y_[sec]}@.scriptVar,
                        @{sec_[sec]_drain_x_fixed}@.scriptVar, @{sec_[sec]_drain_y_fixed}@.scriptVar,
                        @{fixed_section_source_x_[sec2]}@.scriptVar, @{fixed_section_source_y_[sec2]}@.scriptVar,
                        @{ @{fixed_section_source_x_[sec2]}@.scriptVar + @{fixed_section_length_[sec2]}@.scriptVar * cos(@{fixed_section_angle_[sec2]}@.scriptVar / 360 * 2 * 3.1415) }@.eval,
                        @{ @{fixed_section_source_y_[sec2]}@.scriptVar + @{fixed_section_length_[sec2]}@.scriptVar * sin(@{fixed_section_angle_[sec2]}@.scriptVar / 360 * 2 * 3.1415) }@.eval,
                        @{NUM_TECHNICAL_LANES}@.eval[0], @{LANE_WIDTH / 100}@.eval[0]]}@.distanceWorldToEnvModelConst;
                  }@**.for[[lane], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]

               )@
               @(
                  angle_from_sec_[sec]_to_sec_[sec2]_raw := section_[sec2].angle - section_[sec].angle;
                  
                  angle_from_sec_[sec]_to_sec_[sec2] := case
                     angle_from_sec_[sec]_to_sec_[sec2]_raw < 0 : angle_from_sec_[sec]_to_sec_[sec2]_raw + 360;
                     angle_from_sec_[sec]_to_sec_[sec2]_raw >= 360 : angle_from_sec_[sec]_to_sec_[sec2]_raw - 360;
                     TRUE : angle_from_sec_[sec]_to_sec_[sec2]_raw;
                  esac;

                  @{connection_distance_sec_[sec]_to_sec_[sec2]}@*.scalingVariable[geometry] := case -- TODO: We could have several connections for the same sections with different conn. distances.
                     @{
                        outgoing_connection_[con]_of_section_[sec] = [sec2] : dist_[con]_of_section_[sec]_to_[sec2];
                     }@*.for[[con], 0, @{MAXOUTGOINGCONNECTIONS-1}@.eval]
                     TRUE : -1;
                  esac;

                  @{
                     @{arclength_from_sec_[sec]_to_sec_[sec2]_on_lane_[lane]}@*.scalingVariable[distance] := case
                        @{@{
                              angle_from_sec_[sec]_to_sec_[sec2] = [angle] & connection_distance_sec_[sec]_to_sec_[sec2] = [dist] : @{@{[lane]}@.arclengthCubicBezierFromStreetTopology[[angle], @{[dist]}@.geometryEnvModelToWorldConst, @{NUM_TECHNICAL_LANES}@.eval[0], @{LANE_WIDTH / 100}@.eval[0]]}@.distanceWorldToEnvModelConst;
                           }@*.for[[dist], @{MINDISTCONNECTIONS}@.geometryWorldToEnvModelConst, @{MAXDISTCONNECTIONS}@.geometryWorldToEnvModelConst]
                        }@**.for[[angle], 0, 359, @{ANGLEGRANULARITY}@.eval]
                        TRUE : -1;
                     esac;
                  }@***.for[[lane], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]

                  @{
                     @{1}@***.setScriptVar[requires_turning_radius_bounds, force].nil
                     @{min_dist_for_turning_radius_from_sec_[sec]_to_sec_[sec2]}@*.scalingVariable[geometry] := case
                        @{
                           angle_from_sec_[sec]_to_sec_[sec2] = [angle] : min_dist_for_turning_radius_at_angle_[angle];
                        }@*.for[[angle], 0, 359, @{ANGLEGRANULARITY}@.eval]
                        TRUE : @{@{MAXDISTCONNECTIONS}@.geometryWorldToEnvModelConst + 1}@.eval[0];
                     esac;

                     @{
                        INIT outgoing_connection_[con]_of_section_[sec] = [sec2] -> dist_[con]_of_section_[sec]_to_[sec2] >= min_dist_for_turning_radius_from_sec_[sec]_to_sec_[sec2];
                     }@*.for[[con], 0, @{MAXOUTGOINGCONNECTIONS-1}@.eval]
                  }@**.if[@{MIN_TURNING_RADIUS > 0}@.eval]
               )@
               }@****.if[ @{ @{is_section_[sec]_fixed}@.scriptVar && @{is_section_[sec2]_fixed}@.scriptVar && (@{is_section_[sec2]_certain_successor_of_section_[sec]}@.scriptVar || @{is_section_[sec2]_certainly_no_successor_of_section_[sec]}@.scriptVar) }@.eval]


            }@*****.if[@{[sec] != [sec2]}@.eval]
         }@******.for[[sec2], 0, @{SECTIONS - 1}@.eval]
      }@*******.if[@{MODEL_INTERSECTION_GEOMETRY}@.eval] @{ Optionally remove everything geometry-related. }@**********.nil

      @{
         FROZENVAR
         @{
            @{
               @{
                  @{arclength_from_sec_[sec]_to_sec_[sec2]_on_lane_[lane]}@*.scalingVariable[distance] : @{MINDISTCONNECTIONS}@.eval[0] .. @{MAXDISTCONNECTIONS}@.eval[0];
               }@***.for[[lane], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
            }@****.if[@{[sec] != [sec2]}@.eval]
         }@*****.for[[sec2], 0, @{SECTIONS - 1}@.eval]
      }@******.if[@{!MODEL_INTERSECTION_GEOMETRY}@.eval] @{ Insert this geometry-agnostic code when geometry removed. }@**********.nil

   }@*******.for[[sec], 0, @{SECTIONS - 1}@.eval]
   -- EO LOOP [sec] OVER 0..SECTIONS - 1

@{
   @{
      @radius_endpoint_error = 0;
      @{
         if (@{is_section_[sec]_fixed}@.scriptVar) {
            @radius_source_x = @{@{fixed_section_source_x_[sec]}@.scriptVar[0]}@.geometryWorldToEnvModelConst / GEOMETRYSCALING;
            @radius_source_y = @{@{fixed_section_source_y_[sec]}@.scriptVar[0]}@.geometryWorldToEnvModelConst / GEOMETRYSCALING;
            @radius_drain_x = @{@{sec_[sec]_drain_x_fixed}@.scriptVar[0]}@.geometryWorldToEnvModelConst / GEOMETRYSCALING;
            @radius_drain_y = @{@{sec_[sec]_drain_y_fixed}@.scriptVar[0]}@.geometryWorldToEnvModelConst / GEOMETRYSCALING;
            @radius_length = @{@{fixed_section_length_[sec]}@.scriptVar[0]}@.distanceWorldToEnvModelConst / DISTANCESCALING;
            @radius_heading = @{@{fixed_section_angle_[sec]}@.scriptVar[0] / ANGLEGRANULARITY}@.eval[0] * ANGLEGRANULARITY / 180 * 3.141592653589793;
            @radius_endpoint_error = max(radius_endpoint_error, sqrt(
               (radius_drain_x - radius_source_x - radius_length * cos(radius_heading))**2
               + (radius_drain_y - radius_source_y - radius_length * sin(radius_heading))**2));
         } else {
            @radius_length = @{SECTIONSMAXLENGTH}@.distanceWorldToEnvModelConst / DISTANCESCALING;
            @radius_endpoint_error = max(radius_endpoint_error, sqrt(2) * (1 / GEOMETRYSCALING + 0.0052 * radius_length));
         };
      }@*.for[[sec], 0, @{SECTIONS - 1}@.eval]
      radius_endpoint_error + 0.0001
   }@.eval.setScriptVar[turning_radius_endpoint_error].nil
   DEFINE
   @{
      @{min_dist_for_turning_radius_at_angle_[angle]}@.scalingVariable[geometry] := @{[angle]}@.minDistConnectionForTurningRadius[@{MIN_TURNING_RADIUS}@.eval, @{MINDISTCONNECTIONS}@.geometryWorldToEnvModelConst, @{MAXDISTCONNECTIONS}@.geometryWorldToEnvModelConst, @{NUM_TECHNICAL_LANES}@.eval[0], @{LANE_WIDTH / 100}@.eval, @{GEOMETRYSCALING}@.eval, @{ANGLEGRANULARITY}@.eval[0], @{turning_radius_endpoint_error}@.scriptVar];
   }@*.for[[angle], 0, 359, @{ANGLEGRANULARITY}@.eval]
}@**.if[@{MODEL_INTERSECTION_GEOMETRY && MIN_TURNING_RADIUS > 0 && @{requires_turning_radius_bounds}@.scriptVar}@.eval]


VAR    
   ego.on_section : 0 .. @{SECTIONS - 1}@.eval[0];

INIT ego.on_section = 0;

-- Caution: the below variables should remain as is, since they are directly changed by the mc_parker.
DEFINE
   @{
      @{
      @(
   -- Free obstacle [obs]: the MC translates the box by (shift_kx, shift_ky) and grows/shrinks it at the
   -- bottom-right corner by (grow_kw, grow_kh), all in RECT_OBSTACLES_SHIFT_STEP units.
   FROZENVAR
      rect_obstacles_shift_kx_[obs] : @{@{obs_[obs]_shift_min_x}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0] .. @{@{obs_[obs]_shift_max_x}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0];
      rect_obstacles_shift_ky_[obs] : @{@{obs_[obs]_shift_min_y}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0] .. @{@{obs_[obs]_shift_max_y}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0];
      rect_obstacles_grow_kw_[obs] : @{@{obs_[obs]_grow_min_w}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0] .. @{@{obs_[obs]_grow_max_w}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0];
      rect_obstacles_grow_kh_[obs] : @{@{obs_[obs]_grow_min_h}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0] .. @{@{obs_[obs]_grow_max_h}@.scriptVar / RECT_OBSTACLES_SHIFT_STEP}@.eval[0];
   DEFINE
      @{rect_obstacles_tl_x_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_tl_x_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst + @{RECT_OBSTACLES_SHIFT_STEP}@.geometryWorldToEnvModelConst * rect_obstacles_shift_kx_[obs];
      @{rect_obstacles_tl_y_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_tl_y_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst + @{RECT_OBSTACLES_SHIFT_STEP}@.geometryWorldToEnvModelConst * rect_obstacles_shift_ky_[obs];
      @{rect_obstacles_br_x_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_br_x_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst + @{RECT_OBSTACLES_SHIFT_STEP}@.geometryWorldToEnvModelConst * (rect_obstacles_shift_kx_[obs] + rect_obstacles_grow_kw_[obs]);
      @{rect_obstacles_br_y_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_br_y_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst + @{RECT_OBSTACLES_SHIFT_STEP}@.geometryWorldToEnvModelConst * (rect_obstacles_shift_ky_[obs] + rect_obstacles_grow_kh_[obs]);
   INIT rect_obstacles_br_x_[obs] > rect_obstacles_tl_x_[obs] & rect_obstacles_br_y_[obs] > rect_obstacles_tl_y_[obs];
   DEFINE
      )@
      @(
      @{rect_obstacles_tl_x_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_tl_x_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst;
      @{rect_obstacles_tl_y_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_tl_y_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst;
      @{rect_obstacles_br_x_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_br_x_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst;
      @{rect_obstacles_br_y_[obs]}@*.scalingVariable[geometry] := @{@{rect_obstacles_br_y_[obs]}@.scriptVar}@.geometryWorldToEnvModelConst;
      )@
      }@**.if[@{has_obstacle_[obs]_transform}@.scriptVar]
   }@***.for[[obs], 0, @{@{rect_obstacles_tl_xs_size}@.scriptVar - 1}@.eval]
-- EO Caution

-- BEGIN OBSTACLE SYNTH LEMMAS (patched by parking/synth_obstacles.py)
-- END OBSTACLE SYNTH LEMMAS

-- Workspace: every section endpoint, and every taken connector (via its two inner control points; the
-- curve lies in the convex hull of p0..p3), stays inside WORKSPACE_BOUNDs.
@{
   @(
   @{
      INIT section_[sec].source.x >= @{@{workspace_bound_0}@.scriptVar}@.geometryWorldToEnvModelConst & section_[sec].source.x <= @{@{workspace_bound_2}@.scriptVar}@.geometryWorldToEnvModelConst
         & section_[sec].source.y >= @{@{workspace_bound_1}@.scriptVar}@.geometryWorldToEnvModelConst & section_[sec].source.y <= @{@{workspace_bound_3}@.scriptVar}@.geometryWorldToEnvModelConst;
      INIT section_[sec].drain.x >= @{@{workspace_bound_0}@.scriptVar}@.geometryWorldToEnvModelConst & section_[sec].drain.x <= @{@{workspace_bound_2}@.scriptVar}@.geometryWorldToEnvModelConst
         & section_[sec].drain.y >= @{@{workspace_bound_1}@.scriptVar}@.geometryWorldToEnvModelConst & section_[sec].drain.y <= @{@{workspace_bound_3}@.scriptVar}@.geometryWorldToEnvModelConst;
   }@*.for[[sec], 0, @{SECTIONS - 1}@.eval]
   @{
      @{
         @{
            INIT (@{outgoing_connection_[con]_of_section_[sec] = [sec2]}@*.for[[con], 0, @{MAXOUTGOINGCONNECTIONS - 1}@.eval, 1, |]) -> (@{
               conn_[sec]_to_[sec2]_p[i]x >= 300000 * @{@{workspace_bound_0}@.scriptVar}@.geometryWorldToEnvModelConst & conn_[sec]_to_[sec2]_p[i]x <= 300000 * @{@{workspace_bound_2}@.scriptVar}@.geometryWorldToEnvModelConst
               & conn_[sec]_to_[sec2]_p[i]y >= 300000 * @{@{workspace_bound_1}@.scriptVar}@.geometryWorldToEnvModelConst & conn_[sec]_to_[sec2]_p[i]y <= 300000 * @{@{workspace_bound_3}@.scriptVar}@.geometryWorldToEnvModelConst
            }@*.for[[i], 1, 2, 1, &]);
         }@**.if[@{ [sec] != [sec2] && MODEL_INTERSECTION_GEOMETRY }@.eval]
      }@***.for[[sec2], 0, @{SECTIONS - 1}@.eval]
   }@****.for[[sec], 0, @{SECTIONS - 1}@.eval]
   )@
   @()@
}@*****.if[@{MODEL_INTERSECTION_GEOMETRY && @{workspace_bounds_size}@.scriptVar >= 4}@.eval]

@{
   @{
      @{
         -- No source or drain point of section [sec] may lie within obstacle [obs].
         INIT !(section_[sec].source.x >= rect_obstacles_tl_x_[obs] & section_[sec].source.x <= rect_obstacles_br_x_[obs]
               & section_[sec].source.y >= rect_obstacles_tl_y_[obs] & section_[sec].source.y <= rect_obstacles_br_y_[obs]);
         INIT !(section_[sec].drain.x >= rect_obstacles_tl_x_[obs] & section_[sec].drain.x <= rect_obstacles_br_x_[obs]
               & section_[sec].drain.y >= rect_obstacles_tl_y_[obs] & section_[sec].drain.y <= rect_obstacles_br_y_[obs]);
      }@.if[@{MODEL_INTERSECTION_GEOMETRY}@.eval]
   }@*.for[[obs], 0, @{@{rect_obstacles_tl_xs_size}@.scriptVar - 1}@.eval]
}@**.for[[sec], 0, @{SECTIONS - 1}@.eval]

-- The connector of each active connection approximates the cubic Bezier the road graph draws: from the drain
-- p0 of section [sec] to the source p3 of section [sec2], control points p1 = p0 + chord/3 * u_[sec]
-- and p2 = p3 - chord/3 * u_[sec2] (u = rounded section direction; chord is approximated below). It may not overlap
-- obstacle [obs]. We split it at t = j/K (K = OBSTACLE_CONNECTOR_SUBDIVISIONS) into K sub-arcs
-- (de Casteljau). Each sub-arc lies in the convex hull of its own 4 control points q0..q3, which are
-- fixed rational combinations of p0..p3, so requiring the control-point box of each sub-arc to be
-- separated from the obstacle (on x or on y) encloses this MODEL curve only. Reconstruction uses
-- floating-point drains/directions and recomputes the chord; its curve can escape these boxes.
-- Increasing K does not bound that discrepancy. The only nonlinearity is chord * cos/sin (variable
-- times lookup table, like the endpoint relation above); chord = dist * |u_[sec] + u_[sec2]| comes
-- from a lookup table over the angle between both sections.
-- Units: p*, q* are model coordinates scaled by CURVE_SCALE = 300000 (chord x 1000, cos x 100, / 3),
-- q* additionally by K^3; connector_curve_scale = K^3 * CURVE_SCALE (read by parking/synth_obstacles.py).
@{
@(
DEFINE
   connector_curve_scale := @{OBSTACLE_CONNECTOR_SUBDIVISIONS * OBSTACLE_CONNECTOR_SUBDIVISIONS * OBSTACLE_CONNECTOR_SUBDIVISIONS * 300000}@.eval[0];
@{
   @{
      @{
         @{
         @(
   DEFINE
      -- Both sections fixed: exact chord (x 1000), so the control-point offsets are constants.
      conn_[sec]_to_[sec2]_chord := @{ sqrt((@{sec_[sec]_drain_x_fixed}@.scriptVar - @{fixed_section_source_x_[sec2]}@.scriptVar)**2 + (@{sec_[sec]_drain_y_fixed}@.scriptVar - @{fixed_section_source_y_[sec2]}@.scriptVar)**2) * GEOMETRYSCALING * 1000 }@.eval[0];
      conn_[sec]_to_[sec2]_o1x := conn_[sec]_to_[sec2]_chord * cos_of_section_[sec]_angle;
      conn_[sec]_to_[sec2]_o1y := conn_[sec]_to_[sec2]_chord * sin_of_section_[sec]_angle;
      conn_[sec]_to_[sec2]_o2x := conn_[sec]_to_[sec2]_chord * cos_of_section_[sec2]_angle;
      conn_[sec]_to_[sec2]_o2y := conn_[sec]_to_[sec2]_chord * sin_of_section_[sec2]_angle;
         )@
         @(
   DEFINE
      conn_[sec]_to_[sec2]_dangle := (section_[sec2].angle - section_[sec].angle + 360) mod 360;
   FROZENVAR
      conn_[sec]_to_[sec2]_chord : integer; -- chord x 1000 (only meaningful while connected)
   -- A full lookup table over both angles (no chord variable) was ~30x slower in nuXmv.
   INIT conn_[sec]_to_[sec2]_chord = connection_distance_sec_[sec]_to_sec_[sec2] * case
         @{
            conn_[sec]_to_[sec2]_dangle = [d] : @{ abs(cos([d] / 360 * 3.14159265)) * 2000 }@.eval[0];
         }@*.for[[d], 0, 359, @{ANGLEGRANULARITY}@.eval]
         TRUE : 0;
      esac;
   DEFINE
      conn_[sec]_to_[sec2]_o1x := conn_[sec]_to_[sec2]_chord * cos_of_section_[sec]_angle;
      conn_[sec]_to_[sec2]_o1y := conn_[sec]_to_[sec2]_chord * sin_of_section_[sec]_angle;
      conn_[sec]_to_[sec2]_o2x := conn_[sec]_to_[sec2]_chord * cos_of_section_[sec2]_angle;
      conn_[sec]_to_[sec2]_o2y := conn_[sec]_to_[sec2]_chord * sin_of_section_[sec2]_angle;
         )@
         }@**.if[@{ @{is_section_[sec]_fixed}@.scriptVar && @{is_section_[sec2]_fixed}@.scriptVar }@.eval]
   DEFINE
      conn_[sec]_to_[sec2]_p1x := 300000 * section_[sec].drain.x + conn_[sec]_to_[sec2]_o1x;
      conn_[sec]_to_[sec2]_p1y := 300000 * section_[sec].drain.y + conn_[sec]_to_[sec2]_o1y;
      conn_[sec]_to_[sec2]_p2x := 300000 * section_[sec2].source.x - conn_[sec]_to_[sec2]_o2x;
      conn_[sec]_to_[sec2]_p2y := 300000 * section_[sec2].source.y - conn_[sec]_to_[sec2]_o2y;
         @{
            @{
      -- Sub-arc [j], control points q0..q3 (A = K - j, B = j, A1 = A - 1, B1 = B + 1).
      conn_[sec]_to_[sec2]_arc_[j]_q0_[c] := @{(OBSTACLE_CONNECTOR_SUBDIVISIONS - [j])**3 * 300000}@.eval[0] * section_[sec].drain.[c] + (@{3 * [j] * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j])**2}@.eval[0]) * conn_[sec]_to_[sec2]_p1[c] + (@{3 * [j]**2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j])}@.eval[0]) * conn_[sec]_to_[sec2]_p2[c] + @{[j]**3 * 300000}@.eval[0] * section_[sec2].source.[c];
      conn_[sec]_to_[sec2]_arc_[j]_q1_[c] := (@{((OBSTACLE_CONNECTOR_SUBDIVISIONS - [j])**3 - (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j])**2) * 300000}@.eval[0]) * section_[sec].drain.[c] + (@{3 * [j] * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j])**2 + (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j])**2 - 2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j]) * [j]}@.eval[0]) * conn_[sec]_to_[sec2]_p1[c] + (@{3 * [j]**2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j]) + 2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j]) * [j] - [j]**2}@.eval[0]) * conn_[sec]_to_[sec2]_p2[c] + (@{([j]**3 + [j]**2) * 300000}@.eval[0]) * section_[sec2].source.[c];
      conn_[sec]_to_[sec2]_arc_[j]_q2_[c] := (@{((OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1)**3 + (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1)**2) * 300000}@.eval[0]) * section_[sec].drain.[c] + (@{3 * ([j] + 1) * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1)**2 - (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1)**2 + 2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1) * ([j] + 1)}@.eval[0]) * conn_[sec]_to_[sec2]_p1[c] + (@{3 * ([j] + 1)**2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1) - 2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1) * ([j] + 1) + ([j] + 1)**2}@.eval[0]) * conn_[sec]_to_[sec2]_p2[c] + (@{(([j] + 1)**3 - ([j] + 1)**2) * 300000}@.eval[0]) * section_[sec2].source.[c];
      conn_[sec]_to_[sec2]_arc_[j]_q3_[c] := @{(OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1)**3 * 300000}@.eval[0] * section_[sec].drain.[c] + (@{3 * ([j] + 1) * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1)**2}@.eval[0]) * conn_[sec]_to_[sec2]_p1[c] + (@{3 * ([j] + 1)**2 * (OBSTACLE_CONNECTOR_SUBDIVISIONS - [j] - 1)}@.eval[0]) * conn_[sec]_to_[sec2]_p2[c] + @{([j] + 1)**3 * 300000}@.eval[0] * section_[sec2].source.[c];
            }@*.for[[c], @(x)@@(y)@]
         }@**.for[[j], 0, @{OBSTACLE_CONNECTOR_SUBDIVISIONS - 1}@.eval]
      }@***.if[@{ [sec] != [sec2] && MODEL_INTERSECTION_GEOMETRY }@.eval]
   }@****.for[[sec2], 0, @{SECTIONS - 1}@.eval]
}@*****.for[[sec], 0, @{SECTIONS - 1}@.eval]
)@
@()@
}@******.if[@{MODEL_INTERSECTION_GEOMETRY && (@{rect_obstacles_tl_xs_size}@.scriptVar > 0 || @{workspace_bounds_size}@.scriptVar >= 4)}@.eval]

@{
   @{
      @{
         @{
            INIT (@{outgoing_connection_[con]_of_section_[sec] = [sec2]}@*.for[[con], 0, @{MAXOUTGOINGCONNECTIONS - 1}@.eval, 1, |]) -> (
               -- Shortcut: the control-point box of the whole curve misses the obstacle (implies all sub-arcs do).
               ( (300000 * section_[sec].drain.x < 300000 * rect_obstacles_tl_x_[obs] & conn_[sec]_to_[sec2]_p1x < 300000 * rect_obstacles_tl_x_[obs] & conn_[sec]_to_[sec2]_p2x < 300000 * rect_obstacles_tl_x_[obs] & section_[sec2].source.x < rect_obstacles_tl_x_[obs])
               | (300000 * section_[sec].drain.x > 300000 * rect_obstacles_br_x_[obs] & conn_[sec]_to_[sec2]_p1x > 300000 * rect_obstacles_br_x_[obs] & conn_[sec]_to_[sec2]_p2x > 300000 * rect_obstacles_br_x_[obs] & section_[sec2].source.x > rect_obstacles_br_x_[obs])
               | (300000 * section_[sec].drain.y < 300000 * rect_obstacles_tl_y_[obs] & conn_[sec]_to_[sec2]_p1y < 300000 * rect_obstacles_tl_y_[obs] & conn_[sec]_to_[sec2]_p2y < 300000 * rect_obstacles_tl_y_[obs] & section_[sec2].source.y < rect_obstacles_tl_y_[obs])
               | (300000 * section_[sec].drain.y > 300000 * rect_obstacles_br_y_[obs] & conn_[sec]_to_[sec2]_p1y > 300000 * rect_obstacles_br_y_[obs] & conn_[sec]_to_[sec2]_p2y > 300000 * rect_obstacles_br_y_[obs] & section_[sec2].source.y > rect_obstacles_br_y_[obs]) )
               | (
               @{
                  ( (@{conn_[sec]_to_[sec2]_arc_[j]_q[i]_x < connector_curve_scale * rect_obstacles_tl_x_[obs]}@*.for[[i], 0, 3, 1, &])
                  | (@{conn_[sec]_to_[sec2]_arc_[j]_q[i]_x > connector_curve_scale * rect_obstacles_br_x_[obs]}@*.for[[i], 0, 3, 1, &])
                  | (@{conn_[sec]_to_[sec2]_arc_[j]_q[i]_y < connector_curve_scale * rect_obstacles_tl_y_[obs]}@*.for[[i], 0, 3, 1, &])
                  | (@{conn_[sec]_to_[sec2]_arc_[j]_q[i]_y > connector_curve_scale * rect_obstacles_br_y_[obs]}@*.for[[i], 0, 3, 1, &]) )
               }@**.for[[j], 0, @{OBSTACLE_CONNECTOR_SUBDIVISIONS - 1}@.eval, 1, &]
               )
            );
         }@***.if[@{ [sec] != [sec2] && MODEL_INTERSECTION_GEOMETRY }@.eval]
      }@****.for[[obs], 0, @{@{rect_obstacles_tl_xs_size}@.scriptVar - 1}@.eval]
   }@*****.for[[sec2], 0, @{SECTIONS - 1}@.eval]
}@******.for[[sec], 0, @{SECTIONS - 1}@.eval]

--------------------------------------------------------
-- EO Sections
--------------------------------------------------------
