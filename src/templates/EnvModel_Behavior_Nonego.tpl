--------------------------------------------------------
--
-- Begin: Non-ego Spec (generate once per non-ego Vehicle)
--
--------------------------------------------------------

@{
@{
#error UCD_COMPACT_ENCODING requires distinct scaled jump velocities
}@.if[@{@{MIN_JUMP_FROM_VELOCITY}@.velocityWorldToEnvModelConst == @{MAX_JUMP_UNTIL_VELOCITY}@.velocityWorldToEnvModelConst}@.eval]
}@**.if[@{UCD_COMPACT_ENCODING}@.eval]

@{
#error COMPACT_LOCATION_STATE requires ALLOW_ZEROLENGTH_SECTIONS = false
}@.if[@{COMPACT_LOCATION_STATE && ALLOW_ZEROLENGTH_SECTIONS}@.eval]

-- Which location flags exist for each non-ego. Without COMPACT_LOCATION_STATE all of them do. With it, a section flag only
-- exists for sections the car may use (NONEGO_ALLOWED_SECTIONS), a connector flag only if the connection is not certainly
-- absent from the fixed road graph and both of its sections may be used. All other flags are constant 0 (see the declarations).
@{
@{
   @{!COMPACT_LOCATION_STATE || @{nonego_may_use_sec_[i]_[sec]}@.scriptVar[1]}@.eval[0].setScriptVar[nonego_on_sec_alive_[i]_[sec]].nil
   @{
      @{[sec] != [sec2] && (!COMPACT_LOCATION_STATE || (!@{is_section_[sec2]_certainly_no_successor_of_section_[sec]}@.scriptVar[0] && @{nonego_may_use_sec_[i]_[sec]}@.scriptVar[1] && @{nonego_may_use_sec_[i]_[sec2]}@.scriptVar[1]))}@.eval[0].setScriptVar[nonego_con_alive_[i]_[sec]_[sec2]].nil
   }@*.for[[sec2], 0, @{SECTIONS - 1}@.eval]
}@**.for[[sec], 0, @{SECTIONS - 1}@.eval]
}@***.for[[i], 0, @{NONEGOS - 1}@.eval]

-- Whether two non-egos can ever be on the same seclet: they need an allowed section in common (seclets are sections and connectors between them).
@{
@{
   @{@{@{nonego_on_sec_alive_[i]_[sec]}@.scriptVar * @{nonego_on_sec_alive_[j]_[sec]}@.scriptVar}@*.for[[sec], 0, @{SECTIONS - 1}@.eval, 1, +] > 0}@.eval[0].setScriptVar[nonego_pair_shares_[i]_[j]].nil
}@**.for[[j], 0, @{NONEGOS - 1}@.eval]
}@***.for[[i], 0, @{NONEGOS - 1}@.eval]

-- Speed limit in m/s of each connector of the junction task: turns (between sections of different angles) have their own.
@{
@{
   @{20 + (UCD_JUNCTION_TURN_MAX_SPEED - 20) * ((@{fixed_section_angle_[sec]}@.scriptVar[0]) != (@{fixed_section_angle_[sec2]}@.scriptVar[0]))}@.eval.setScriptVar[connector_max_speed_[sec]_[sec2]].nil
}@*.for[[sec2], 0, @{SECTIONS - 1}@.eval]
}@**.for[[sec], 0, @{SECTIONS - 1}@.eval]

   @{
VAR
      ego.a : integer;  -- Mock EGO interface...
   }@******.if[@{EGOLESS && !UCD_COMPACT_ENCODING}@.eval]

   @{
@{
@{
@(
#if defined(VFM_TASK7_PARKED_POS_[i]) && VFM_TASK7_PARKED_POS_[i] >= 0 && VFM_TASK7_PARKED_POS_[i] <= @{fixed_section_length_0}@.scriptVar.distanceWorldToEnvModelConst
#define VFM_TASK7_PARKED_[i] 1
#else
#define VFM_TASK7_PARKED_[i] 0
#endif
)@
@(
#define VFM_TASK7_PARKED_[i] 0
)@
}@**.if[@{UCD_COMPACT_ENCODING && SECTIONS == 1 && @{fixed_section_length_0}@.isScriptVarDeclared && @{UCD_MIN_VELOCITY_TO_ALLOW_LC}@.velocityWorldToEnvModelConst > 0}@.eval]
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
VAR
@{
@(
   @{veh___6[i]9___.time_since_last_lc}@*.scalingVariable[time] : 0..min_time_between_lcs;
)@
@(
   @{veh___6[i]9___.time_since_last_lc}@*.scalingVariable[time] : -1..min_time_between_lcs;        -- enough time has expired since the last lc happened
    veh___6[i]9___.do_lane_change : boolean;                   -- signal that a lane change is ongoing
    veh___6[i]9___.abort_lc : boolean;                         -- signal that an ongoing lane change is aborted
    veh___6[i]9___.lc_direction : {ActionDir____LEFT, ActionDir____CENTER, ActionDir____RIGHT};         -- the direction in which the lane change takes place
    veh___6[i]9___.turn_signals : {ActionDir____LEFT, ActionDir____CENTER, ActionDir____RIGHT};         -- the direction in which the turn signals are set
    @{veh___6[i]9___.lc_timer}@*.scalingVariable[time] : -1..complete_lane_change_latest_after;     -- timer such that the lc does eventually finish
    veh___6[i]9___.change_lane_now : 0..1;                     -- variable for the non-deterministic choice whether we now change the lane
)@
}@******.if[@{SIMPLE_LC}@.eval]

@{
#if VFM_TASK7_PARKED_[i]
DEFINE
   veh___6[i]9___.abs_pos := VFM_TASK7_PARKED_POS_[i];
   veh___6[i]9___.prev_abs_pos := case cnt = 0 : 0; TRUE : VFM_TASK7_PARKED_POS_[i]; esac;
   veh___6[i]9___.v := 0;
   veh___6[i]9___.lane_coordinate := VFM_TASK7_PARKED_LANE_[i];
VAR
#else
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
   @{veh___6[i]9___.abs_pos}@*.scalingVariable[distance] : integer; -- absolute position on current seclet
   @{veh___6[i]9___.prev_abs_pos}@*.scalingVariable[distance] : integer;
@{#endif}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
    @{veh___6[i]9___.prev_rel_pos}@*.scalingVariable[distance] : integer;
@{#if !VFM_TASK7_PARKED_[i]}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
@{
    @{veh___6[i]9___.a}@*.scalingVariable[acceleration] : integer;    -- accel in m/s^2, (assume positive accel up to 6m/s^2, which is already a highly tuned sports car)
}@******.if[@{!UCD_COMPACT_ENCODING}@.eval]
    @{veh___6[i]9___.v}@*.scalingVariable[velocity] : integer;
@{
   veh___6[i]9___.lane_coordinate : integer;
}@******.if[@{UCD_COMPACT_ENCODING && !FINITE_LANE_COORDINATE}@.eval]
@{
   veh___6[i]9___.lane_coordinate : 0 .. @{2 * (NUM_TECHNICAL_LANES - 1)}@.eval[0];
}@******.if[@{UCD_COMPACT_ENCODING && FINITE_LANE_COORDINATE}@.eval]
@{#endif}@******.if[@{UCD_COMPACT_ENCODING}@.eval]

@{
@(
   INVAR veh___6[i]9___.lane_coordinate >= 0 & veh___6[i]9___.lane_coordinate <= @{2 * (NUM_TECHNICAL_LANES - 1)}@.eval[0];
   DEFINE
   @{
   veh___6[i]9___.lane_b[j] := veh___6[i]9___.lane_coordinate >= @{2 * [j] - 1}@.eval[0] & veh___6[i]9___.lane_coordinate <= @{2 * [j] + 1}@.eval[0];
   }@*.for[[j], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
   VAR
   )@
   @(
    @{
    veh___6[i]9___.lane_b[j] : boolean;
    }@.for[[j], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
   )@
   }@******.if[@{UCD_COMPACT_ENCODING}@.eval]

    -- TODO: Assigning sections to cars MIGHT be more efficient the other way around,
    -- i.e., having logic for the three integer variables and calculating the bools from that.
     
      veh___6[i]9___.on_straight_section : -1 .. @{SECTIONS - 1}@.eval[0];
      veh___6[i]9___.traversion_from : -1 .. @{SECTIONS - 1}@.eval[0];
      veh___6[i]9___.traversion_to : -1 .. @{SECTIONS - 1}@.eval[0];

      INVAR veh___6[i]9___.on_straight_section = -1 -> (veh___6[i]9___.traversion_from != -1 & veh___6[i]9___.traversion_from != -1);
      INVAR (veh___6[i]9___.traversion_from != -1 | veh___6[i]9___.traversion_from != -1) -> veh___6[i]9___.on_straight_section = -1;
      INVAR veh___6[i]9___.traversion_from = -1 <-> veh___6[i]9___.traversion_to = -1;

      @{
         @{VAR veh___6[i]9___.is_on_sec_[sec2] : 0..1;}@.if[@{nonego_on_sec_alive_[i]_[sec2]}@.scriptVar]
         @{DEFINE veh___6[i]9___.is_on_sec_[sec2] := 0;}@.if[@{!@{nonego_on_sec_alive_[i]_[sec2]}@.scriptVar}@.eval]
         INVAR (veh___6[i]9___.is_on_sec_[sec2] = 1) <-> (veh___6[i]9___.on_straight_section = [sec2]);
         @{
            @{
            VAR veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] : 0..1;
            }@.if[@{nonego_con_alive_[i]_[sec]_[sec2]}@.scriptVar]
            @{
            DEFINE veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] := 0;
            }@.if[@{[sec] != [sec2] && !@{nonego_con_alive_[i]_[sec]_[sec2]}@.scriptVar}@.eval]
            @{
            INVAR (veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 1) <-> (veh___6[i]9___.traversion_from = [sec] & veh___6[i]9___.traversion_to = [sec2]);
            }@.if[@{[sec] != [sec2]}@.eval]
         }@*.for[[sec], 0, @{SECTIONS - 1}@.eval]
      }@**.for[[sec2], 0, @{SECTIONS - 1}@.eval]

	}@***.for[[i], 0, @{NONEGOS - 1}@.eval]

   
   @{
      INVAR @{veh___6[i]9___.is_on_sec_[sec]}@*.for[[sec], 0, @{SECTIONS - 1}@.eval, 1, +]
         @{@{@{+ veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2]}@.if[@{[sec] != [sec2]}@.eval]}@*.for[[sec], 0, @{SECTIONS - 1}@.eval]}@**.for[[sec2], 0, @{SECTIONS - 1}@.eval] = 1;

      @{
         -- A vehicle between two lanes may finish its lane change while speeding up again, otherwise it is trapped at a section end in front of a connector.
         TRANS veh___6[i]9___.time_since_last_lc < min_time_between_lcs @{| abs(veh___6[i]9___.v) < @{UCD_MIN_VELOCITY_TO_ALLOW_LC}@.velocityWorldToEnvModelConst & (veh___6[i]9___.lane_single | abs(next(veh___6[i]9___.v)) < @{UCD_MIN_VELOCITY_TO_ALLOW_LC}@.velocityWorldToEnvModelConst) }@****.if[@{UCD}@.eval] -> veh___6[i]9___.lane_unchanged;
         TRANS veh___6[i]9___.lane_unchanged | veh___6[i]9___.lane_move_down | veh___6[i]9___.lane_move_up;
      }@******.if[@{SIMPLE_LC}@.eval]

	}@***.for[[i], 0, @{NONEGOS - 1}@.eval]


DEFINE

-- Make sure non-egos do not drive on the GREEN.

@{
veh___6[i]9___.on_lane_min := case
   @{veh___6[i]9___.lane_b[j] : [j];
   }@.for[[j], 0, @{NUM_TECHNICAL_LANES - 2}@.eval]TRUE : @{NUM_TECHNICAL_LANES - 1}@.eval[0];
esac;

}@*.for[[i], 0, @{NONEGOS - 1}@.eval]
@{

veh___6[i]9___.on_lane_max := case
   @{veh___6[i]9___.lane_b[j] : [j];
   }@.for[[j], @{NUM_TECHNICAL_LANES - 1}@.eval, 1, -1]TRUE : 0;
esac;

}@*.for[[i], 0, @{NONEGOS - 1}@.eval]

@{@{
   -- veh___6[i]9___.prohibit_lanes_up_to_[j] := @{!veh___6[i]9___.lane_b[k]}@.for[[k], 0, [j], 1, &];
}@*.for[[j], 0, @{NUM_TECHNICAL_LANES - 2}@.eval]}@**.for[[i], 0, @{NONEGOS - 1}@.eval].nil

@{@{
   -- veh___6[i]9___.prohibit_lanes_from_[j] := @{!veh___6[i]9___.lane_b[k]}@.for[[k], [j], @{NUM_TECHNICAL_LANES - 1}@.eval, 1, &];
}@*.for[[j], 1, @{NUM_TECHNICAL_LANES - 1}@.eval]}@**.for[[i], 0, @{NONEGOS - 1}@.eval].nil

@{
@{
   INVAR veh___6[i]9___.on_straight_section = [sec]
   -> ((veh___6[i]9___.abs_pos < section_[sec]_segment_0_pos_begin) -> 
   (veh___6[i]9___.on_lane_min >= section_[sec]_segment_0_min_lane & veh___6[i]9___.on_lane_max <= section_[sec]_segment_0_max_lane));

   @{
   INVAR veh___6[i]9___.on_straight_section = [sec]
   -> ((veh___6[i]9___.abs_pos + veh_length >= section_[sec]_segment_[num]_pos_begin & veh___6[i]9___.abs_pos < section_[sec]_segment_@{[num] + 1}@.eval[0]_pos_begin) -> 
   (veh___6[i]9___.on_lane_min >= section_[sec]_segment_[num]_min_lane & veh___6[i]9___.on_lane_max <= section_[sec]_segment_[num]_max_lane));
   }@*.for[[num], 0, @{SEGMENTS - 2}@.eval]

   INVAR veh___6[i]9___.on_straight_section = [sec]
   -> ((veh___6[i]9___.abs_pos >= section_[sec]_segment_@{SEGMENTS - 1}@.eval[0]_pos_begin) -> 
   (veh___6[i]9___.on_lane_min >= section_[sec]_segment_@{SEGMENTS - 1}@.eval[0]_min_lane & veh___6[i]9___.on_lane_max <= section_[sec]_segment_@{SEGMENTS - 1}@.eval[0]_max_lane));

}@**.for[[i], 0, @{NONEGOS - 1}@.eval]
}@***.for[[sec], 0, @{SECTIONS - 1}@.eval]

-- EO Make sure non-egos do not drive on the GREEN.
-- TODO: KEEP_EGO_FROM_GREEN has not been implemented, yet, with the new approach "ego = veh[0]". (I.e., ego is ALWAYS kept off green, it cannot be DEactivated.)

DEFINE
   distance_between_normalized_lanes_cm := @{LANE_WIDTH * (NUMLANES / NUM_TECHNICAL_LANES / 2)}@.eval[0]; -- This is the distance between half-lanes on the "technical" level, i.e., the most fine-granular lateral distance we have.

	@{
    -- >>> Car [i] <<<
@{
@(
   @{
   veh___6[i]9___.lane_[k] := veh___6[i]9___.lane_coordinate = @{2 * [k]}@.eval[0];
   }@*.for[[k], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
   @{
   veh___6[i]9___.lane_[k]_@{[k] + 1}@.eval[0] := veh___6[i]9___.lane_coordinate = @{2 * [k] + 1}@.eval[0];
   }@*.for[[k], 0, @{NUM_TECHNICAL_LANES - 2}@.eval]
)@
@(
    veh___6[i]9___.lane_0 := veh___6[i]9___.lane_b0 @{& !veh___6[i]9___.lane_b[j]}@.for[[j], 1, @{NUM_TECHNICAL_LANES - 1}@.eval];
    @{
    veh___6[i]9___.lane_@{[k]-1}@.eval[0]_[k] := @{@{!}@.if[@{[j] != [k] - 1 && [j] != [k]}@.eval]veh___6[i]9___.lane_b[j] }@*.for[[j], 0, @{NUM_TECHNICAL_LANES - 1}@.eval, 1, &];
    veh___6[i]9___.lane_[k] := @{@{!}@.if[@{[k] != [j]}@.eval]veh___6[i]9___.lane_b[j] }@*.for[[j], 0, @{NUM_TECHNICAL_LANES - 1}@.eval, 1, &];
    }@***.for[[k], 1, @{NUM_TECHNICAL_LANES - 1}@.eval]
)@
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]

    @{
    @{0}@**.setScriptVar[normalized_lane_counter, force].nil
    veh___6[i]9___.normalized_lane_@{normalized_lane_counter}@**.scriptVar := veh___6[i]9___.lane_0;

   @{}@**.setScriptVar[on_normalized_lane_logic, force].nil
   @{########### on_normalized_lane_logic ##########}@.nil
   @{@{on_normalized_lane_logic}@**.scriptVar
        veh___6[i]9___.normalized_lane_@{normalized_lane_counter}@**.scriptVar : @{normalized_lane_counter}@**.scriptVar;}@**.setScriptVar[on_normalized_lane_logic, force].nil
   @{########### EO on_normalized_lane_logic ##########}@.nil

    @{
    @{@{1 + @{normalized_lane_counter}@**.scriptVar}@**.eval[0]}@**.setScriptVar[normalized_lane_counter, force].nil
    veh___6[i]9___.normalized_lane_@{normalized_lane_counter}@**.scriptVar := veh___6[i]9___.lane_@{[k]-1}@**.eval[0]_[k];

   @{########### on_normalized_lane_logic ##########}@.nil
   @{@{on_normalized_lane_logic}@**.scriptVar
        veh___6[i]9___.normalized_lane_@{normalized_lane_counter}@**.scriptVar : @{normalized_lane_counter}@**.scriptVar;}@**.setScriptVar[on_normalized_lane_logic, force].nil
   @{########### EO on_normalized_lane_logic ##########}@.nil

    @{@{1 + @{normalized_lane_counter}@**.scriptVar}@**.eval[0]}@**.setScriptVar[normalized_lane_counter, force].nil
    veh___6[i]9___.normalized_lane_@{normalized_lane_counter}@**.scriptVar := veh___6[i]9___.lane_[k];

   @{########### on_normalized_lane_logic ##########}@.nil
   @{@{on_normalized_lane_logic}@**.scriptVar
        veh___6[i]9___.normalized_lane_@{normalized_lane_counter}@**.scriptVar : @{normalized_lane_counter}@**.scriptVar;}@**.setScriptVar[on_normalized_lane_logic, force].nil
   @{########### EO on_normalized_lane_logic ##########}@.nil

    }@***.for[[k], 1, @{NUM_TECHNICAL_LANES - 1}@.eval]
   }@.removeBlankLines


@{
@(
   veh___6[i]9___.on_normalized_lane := veh___6[i]9___.lane_coordinate;
)@
@(
   veh___6[i]9___.on_normalized_lane := case
        @{on_normalized_lane_logic}@**.scriptVar
        TRUE: 0;
    esac;
)@
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]

    veh___6[i]9___.lane_min := veh___6[i]9___.lane_0;
    veh___6[i]9___.lane_max := veh___6[i]9___.lane_@{NUM_TECHNICAL_LANES - 1}@.eval[0];
    veh___6[i]9___.lane_single := @{veh___6[i]9___.lane_[j] }@*.for[[j], 0, @{NUM_TECHNICAL_LANES - 1}@.eval, 1, |];
    veh___6[i]9___.lane_crossing := FALSE @{| veh___6[i]9___.lane_@{[j]-1}@.eval[0]_[j]}@*.for[[j], 1, @{NUM_TECHNICAL_LANES - 1}@.eval];
@{
@(
    veh___6[i]9___.lane_unchanged := veh___6[i]9___.lane_coordinate = next(veh___6[i]9___.lane_coordinate);
    veh___6[i]9___.lane_delta := next(veh___6[i]9___.lane_coordinate) - veh___6[i]9___.lane_coordinate;
    veh___6[i]9___.lane_distance := abs(veh___6[i]9___.lane_delta);
    veh___6[i]9___.lane_jump_allowed := veh___6[i]9___.lane_distance <= m_j &
       ((vel_min_j > vel_max_j & (next(veh___6[i]9___.v) - vel_min_j) * (m_j - 1) < (m_j - veh___6[i]9___.lane_distance + 1) * (vel_min_j - vel_max_j))
        | (vel_min_j < vel_max_j & (next(veh___6[i]9___.v) - vel_min_j) * (m_j - 1) > (m_j - veh___6[i]9___.lane_distance + 1) * (vel_min_j - vel_max_j)));
    veh___6[i]9___.lane_move_down :=
       veh___6[i]9___.lane_jump_allowed & (veh___6[i]9___.lane_delta < 0
       | (veh___6[i]9___.lane_coordinate = 0 & veh___6[i]9___.lane_delta = 0));
    veh___6[i]9___.lane_move_up :=
       veh___6[i]9___.lane_jump_allowed & (veh___6[i]9___.lane_delta > 0
       | (veh___6[i]9___.lane_coordinate = @{2 * (NUM_TECHNICAL_LANES - 1)}@.eval[0] & veh___6[i]9___.lane_delta = 0));
   )@
   @(
    veh___6[i]9___.lane_unchanged := @{veh___6[i]9___.lane_b[j] = next(veh___6[i]9___.lane_b[j])}@.for[[j], 0, @{NUM_TECHNICAL_LANES - 1}@.eval, 1, &];


   -- Interpolate linearly between MAX_JUMP_UNTIL_VELOCITY and MIN_JUMP_FROM_VELOCITY from MAX_JUMP_OVER_TECHNICAL_LANES to 1.

    max_jump_lanes_[i] := m_j - (veh___6[i]9___.v - vel_min_j) * (m_j - 1) / (vel_min_j - vel_max_j);

    veh___6[i]9___.lane_move_down := 
                      @{(veh___6[i]9___.normalized_lane_[j] -> next(@{(@{[j] - max(0, [k])}@.eval[0] <= max_jump_lanes_[i] & veh___6[i]9___.normalized_lane_@{max(0, [k])}@.eval[0])}@*.for[[k], @{[j] - MAX_JUMP_OVER_TECHNICAL_LANES }@.eval, @{[j] - 1}@.eval, 1, |]))
                      }@**.for[[j], 0, @{normalized_lane_counter}@.scriptVar, 1, &];
    veh___6[i]9___.lane_move_up :=
                      @{(veh___6[i]9___.normalized_lane_[j] -> next(@{(@{min(@{normalized_lane_counter}@.scriptVar, [k]) - [j]}@.eval[0] <= max_jump_lanes_[i] & veh___6[i]9___.normalized_lane_@{min(@{normalized_lane_counter}@.scriptVar, [k])}@.eval[0])}@*.for[[k], @{[j] + 1}@.eval, @{[j] + MAX_JUMP_OVER_TECHNICAL_LANES}@.eval, 1, |]))
                      }@**.for[[j], 0, @{normalized_lane_counter}@.scriptVar, 1, &];


)@
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
   @{################# NOTE THAT THIS PART IS CHANGED AS COMPARED TO TACAS VERSION (might be inefficient) ###################}@.nil
   @{################# FORMERLY: veh___6[i]9___.laterally_overlapping_with_veh_[j] := ((veh___6[i]9___.lane_b1 & veh___6[j]9___.lane_b1) | (veh___6[i]9___.lane_b2 & veh___6[j]9___.lane_b2) | (veh___6[i]9___.lane_b3 & veh___6[j]9___.lane_b3)); ###################}@.nil
   @{################# We now change this part again for the "smoother lane changes" feature (2026-03-13) ###################}@.nil
	@{################# FORMERLY:
   @{
   veh___6[i]9___.laterally_overlapping_with_veh_[k] := (FALSE
      @{| ((veh___6[k]9___.lane_b[j] & veh___6[i]9___.lane_b[j]) @{) --}@******.if[@{EGOLESS}@.eval]  @{& !(veh___6[k]9___.lane_b@{[j]-1}@.eval[0] & veh___6[i]9___.lane_b@{[j]+1}@.eval[0]) & !(veh___6[k]9___.lane_b@{[j]+1}@.eval[0] & veh___6[i]9___.lane_b@{[j]-1}@.eval[0])}@.if[@{[j] > 0 && [j] < NUM_TECHNICAL_LANES - 1}@.eval] )
      }@**.for[[j], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
   );
   }@***.for[[k], 0, @{[i]}@.sub[1]]}@.nil
	
   @{
      veh___6[i]9___.lateral_normalized_distance_to_veh_[k] := abs(veh___6[i]9___.on_normalized_lane - veh___6[k]9___.on_normalized_lane);
      veh___6[i]9___.lateral_distance_to_veh_[k] := distance_between_normalized_lanes_cm * veh___6[i]9___.lateral_normalized_distance_to_veh_[k];
      veh___6[i]9___.laterally_overlapping_with_veh_[k] := veh___6[i]9___.lateral_distance_to_veh_[k] <= @{VEHICLE_WIDTH}@.eval[0]; -- TODO: Theoretically, we can create a purely boolean structure as before at compile time.

   }@***.for[[k], 0, @{[i]}@.sub[1]]

	}@****.for[[i], 0, @{NONEGOS - 1}@.eval]


@{
-- >>> Car [i] <<<


@{
INIT 
   veh___6[i]9___.abs_pos >= @{@(0)@@(@{-INITPOSRANGENONEGOS}@.distanceWorldToEnvModelConst)@}@******.if[@{SECTIONS > 1}@.eval] & veh___6[i]9___.abs_pos <= @{INITPOSRANGENONEGOS}@.distanceWorldToEnvModelConst; -- TODO: Should be replaced by length of resp. section.
}@.if[@{!UCD}@.eval]

DEFINE
   veh___6[i]9___.rel_pos := veh___6[i]9___.abs_pos - ego.abs_pos; -- relative position to ego in m (valid only if ego is on same section), rel_pos < 0 means the rear bumber of the other vehicle is behind the rear bumper of the ego
   veh___6[i]9___.next_abs_pos := veh___6[i]9___.abs_pos + next(veh___6[i]9___.v);

INVAR
    veh___6[i]9___.lane_single | veh___6[i]9___.lane_crossing;

INVAR
@{
    (a_min <= veh___6[i]9___.a & veh___6[i]9___.a <= a_max) &
}@******.if[@{!UCD_COMPACT_ENCODING}@.eval]
    (-max_vel <= veh___6[i]9___.v & veh___6[i]9___.v <= max_vel);

-- MAX/MIN velocities per lane.
@{@FACTOR = NUMLANES / NUM_TECHNICAL_LANES}@.eval.nil

@{
INVAR veh___6[i]9___.lane_b@{#j}@.eval[0] -> (veh___6[i]9___.v >= @{@{LANES_MIN_SPEEDS}@.printHeap.at[@{trunc(FACTOR * #j)}@.eval[0]]}@.velocityWorldToEnvModelConst & veh___6[i]9___.v <= @{@{LANES_MAX_SPEEDS}@.printHeap.at[@{trunc(FACTOR * #j)}@.eval[0]]}@.velocityWorldToEnvModelConst );
}@***.for[#j, 0, @{NUM_TECHNICAL_LANES - 1}@.eval]

-- Lookup table to speed-up non-linear calculations
DEFINE
@{
square_of_veh_v_[i] := case
   @{veh___6[i]9___.v = [x] : @{[x] ** 2}@.eval[0];
   }@*.for[[x], 0, @{@{MAXSPEEDNONEGO}@***.velocityWorldToEnvModelConst - 1}@.eval[0]]
   TRUE: @{@{MAXSPEEDNONEGO}@***.velocityWorldToEnvModelConst ** 2}@.eval[0];
esac;

veh___6[i]9___.v_kmh := (veh___6[i]9___.v * 36) / 10;
}@.if[@{!UCD}@.eval]

veh___6[i]9___.halber_tacho := 0;
-- case -- comment in for halber tacho calculation.
--    veh___6[i]9___.v_kmh <= 50 : veh___6[i]9___.v; -- TODO: Is this correct when considering scaling? (I think it should be.)
--    TRUE : veh___6[i]9___.v_kmh / 2;
-- esac;

@{
@{
DEFINE veh_[i]_and_veh_[j]_on_same_seclet := 
veh___6[i]9___.on_straight_section = veh___6[j]9___.on_straight_section & veh___6[i]9___.traversion_from = veh___6[j]9___.traversion_from & veh___6[i]9___.traversion_to = veh___6[j]9___.traversion_to;
}@.if[@{!COMPACT_LOCATION_STATE || @{nonego_pair_shares_[i]_[j]}@.scriptVar}@.eval]
@{
-- Cars [i] and [j] have no seclet in common, so they are never on the same seclet.
DEFINE veh_[i]_and_veh_[j]_on_same_seclet := FALSE;
}@.if[@{COMPACT_LOCATION_STATE && !@{nonego_pair_shares_[i]_[j]}@.scriptVar}@.eval]

DEFINE veh_[j]_and_veh_[i]_on_same_seclet := veh_[i]_and_veh_[j]_on_same_seclet;

DEFINE veh_[i]_and_veh_[j]_laterally_overlapping := veh___6[i]9___.laterally_overlapping_with_veh_[j];
DEFINE veh_[j]_and_veh_[i]_laterally_overlapping := veh_[i]_and_veh_[j]_laterally_overlapping;

INVAR -- Non-Ego cars may not collide (except in INIT state, when in UCD mode).
@{cnt = 0 | }@.if[@{UCD}@.eval]
    (veh_[i]_and_veh_[j]_on_same_seclet -> (veh___6[i]9___.laterally_overlapping_with_veh_[j] -> (abs(veh___6[j]9___.abs_pos - veh___6[i]9___.abs_pos) > (veh_length + (veh___6[i]9___.halber_tacho * @{10 * SAFETY_DISTANCE_FACTOR_NONEGO}@.eval[0]) / 10))));

INVAR -- Non-Ego cars may not "jump" over each other.
   veh_[i]_and_veh_[j]_on_same_seclet
   & !veh___6[i]9___.has_arrived_at_next_seclet_in_last_cycle
   & !veh___6[i]9___.has_arrived_at_previous_seclet_in_last_cycle
   & !veh___6[j]9___.has_arrived_at_next_seclet_in_last_cycle
   & !veh___6[j]9___.has_arrived_at_previous_seclet_in_last_cycle -> (
       !(veh___6[i]9___.laterally_overlapping_with_veh_[j] & (veh___6[j]9___.prev_abs_pos < veh___6[i]9___.prev_abs_pos) & (veh___6[j]9___.abs_pos >= veh___6[i]9___.abs_pos)) &
       !(veh___6[i]9___.laterally_overlapping_with_veh_[j] & (veh___6[i]9___.prev_abs_pos < veh___6[j]9___.prev_abs_pos) & (veh___6[i]9___.abs_pos >= veh___6[j]9___.abs_pos)));
	
}@*.for[[j], 0, @{[i]}@.sub[1]]}@**.for[[i], 0, @{NONEGOS - 1}@.eval]

-- Collision checks for cars on different straight connectors whose lanes cross (e.g., two roads crossing in a junction).
-- Only fixed sections with fixed straight connectors (collinear, same angle) are considered; other connectors (turns) are ignored.
-- The station of a car along a straight route a->b runs continuously over section a, the connector, and section b (0 = connector start).
-- Cars on the same straight route but different seclets (e.g., section end and connector start) are checked via their stations.

@{
@{
@{
@{
DEFINE
   veh___6[i]9___.on_straight_route_[a]_to_[b] := veh___6[i]9___.is_on_sec_[a] = 1 | veh___6[i]9___.is_traversing_from_sec_[a]_to_sec_[b] = 1 | veh___6[i]9___.is_on_sec_[b] = 1;
   veh___6[i]9___.station_on_straight_route_[a]_to_[b] := case
      veh___6[i]9___.is_on_sec_[a] = 1 : veh___6[i]9___.abs_pos - section_[a]_end;
      veh___6[i]9___.is_on_sec_[b] = 1 : veh___6[i]9___.abs_pos + arclength_from_sec_[a]_to_sec_[b]_on_lane_0;
      TRUE : veh___6[i]9___.abs_pos;
   esac;
}@*.for[[i], 0, @{NONEGOS - 1}@.eval]
@{
@{
INVAR cnt = 0 | !(veh___6[i]9___.on_straight_route_[a]_to_[b] & veh___6[j]9___.on_straight_route_[a]_to_[b] & !veh_[i]_and_veh_[j]_on_same_seclet
   & veh___6[i]9___.laterally_overlapping_with_veh_[j]
   & abs(veh___6[i]9___.station_on_straight_route_[a]_to_[b] - veh___6[j]9___.station_on_straight_route_[a]_to_[b]) <= veh_length);
}@.for[[j], 0, @{[i]}@.sub[1]]
}@*.for[[i], 0, @{NONEGOS - 1}@.eval]
}@**.if[@{
   @jx_p = (@{fixed_section_angle_[a]}@.scriptVar[0]) / 180 * 3.14159265358979;
   @jx_dx = (@{fixed_section_source_x_[b]}@.scriptVar[0]) - (@{fixed_section_source_x_[a]}@.scriptVar[0]) - (@{fixed_section_length_[a]}@.scriptVar[0]) * cos(jx_p);
   @jx_dy = (@{fixed_section_source_y_[b]}@.scriptVar[0]) - (@{fixed_section_source_y_[a]}@.scriptVar[0]) - (@{fixed_section_length_[a]}@.scriptVar[0]) * sin(jx_p);
   MODEL_INTERSECTION_GEOMETRY && @{is_section_[a]_fixed}@.scriptVar[0] && @{is_section_[b]_fixed}@.scriptVar[0]
      && @{is_section_[b]_certain_successor_of_section_[a]}@.scriptVar[0]
      && (@{fixed_section_angle_[a]}@.scriptVar[0]) == (@{fixed_section_angle_[b]}@.scriptVar[0])
      && (cos(jx_p) * jx_dy - sin(jx_p) * jx_dx) ** 2 < 0.0001 && cos(jx_p) * jx_dx + sin(jx_p) * jx_dy > 0
}@.eval]
}@***.for[[b], 0, @{SECTIONS - 1}@.eval]
}@****.for[[a], 0, @{SECTIONS - 1}@.eval]

@{
@{
@{
@{
@{
@{
@{
@(
@{
@{
@{
DEFINE veh_[i]_on_[a]_to_[b]_and_veh_[j]_on_[c]_to_[e]_lanes_[kk]_overlapping :=
   veh___6[i]9___.on_straight_route_[a]_to_[b] & veh___6[j]9___.on_straight_route_[c]_to_[e]
   & veh___6[i]9___.on_normalized_lane = @{jx_ki_[a]_[b]_[c]_[e]_[kk]}@.eval[0] & veh___6[j]9___.on_normalized_lane = @{jx_kj_[a]_[b]_[c]_[e]_[kk]}@.eval[0]
   & abs(veh___6[i]9___.station_on_straight_route_[a]_to_[b] - @{jx_t_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < @{jx_t_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst
   & abs(veh___6[j]9___.station_on_straight_route_[c]_to_[e] - @{jx_s_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < @{jx_s_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst;

INVAR cnt = 0 | !veh_[i]_on_[a]_to_[b]_and_veh_[j]_on_[c]_to_[e]_lanes_[kk]_overlapping;
}@.for[[j], 0, @{NONEGOS - 1}@.eval]
}@.for[[i], 0, @{NONEGOS - 1}@.eval]
}@.if[@{!jx_factor_[a]_[b]_[c]_[e]}@.eval]
@{
@{
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first :=
   veh___6[i]9___.on_straight_route_[a]_to_[b]
   & veh___6[i]9___.on_normalized_lane = @{jx_ki_[a]_[b]_[c]_[e]_[kk]}@.eval[0]
   & abs(veh___6[i]9___.station_on_straight_route_[a]_to_[b] - @{jx_t_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < @{jx_t_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second :=
   veh___6[i]9___.on_straight_route_[c]_to_[e]
   & veh___6[i]9___.on_normalized_lane = @{jx_kj_[a]_[b]_[c]_[e]_[kk]}@.eval[0]
   & abs(veh___6[i]9___.station_on_straight_route_[c]_to_[e] - @{jx_s_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < @{jx_s_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first_at_1_of_3 :=
   veh___6[i]9___.on_straight_route_[a]_to_[b] & next(veh___6[i]9___.on_straight_route_[a]_to_[b])
   & (veh___6[i]9___.on_normalized_lane = @{jx_ki_[a]_[b]_[c]_[e]_[kk]}@.eval[0] | next(veh___6[i]9___.on_normalized_lane) = @{jx_ki_[a]_[b]_[c]_[e]_[kk]}@.eval[0])
   & abs(2 * veh___6[i]9___.station_on_straight_route_[a]_to_[b] + 1 * next(veh___6[i]9___.station_on_straight_route_[a]_to_[b]) - 3 * @{jx_t_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < 3 * @{jx_t_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first_at_2_of_3 :=
   veh___6[i]9___.on_straight_route_[a]_to_[b] & next(veh___6[i]9___.on_straight_route_[a]_to_[b])
   & (veh___6[i]9___.on_normalized_lane = @{jx_ki_[a]_[b]_[c]_[e]_[kk]}@.eval[0] | next(veh___6[i]9___.on_normalized_lane) = @{jx_ki_[a]_[b]_[c]_[e]_[kk]}@.eval[0])
   & abs(1 * veh___6[i]9___.station_on_straight_route_[a]_to_[b] + 2 * next(veh___6[i]9___.station_on_straight_route_[a]_to_[b]) - 3 * @{jx_t_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < 3 * @{jx_t_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second_at_1_of_3 :=
   veh___6[i]9___.on_straight_route_[c]_to_[e] & next(veh___6[i]9___.on_straight_route_[c]_to_[e])
   & (veh___6[i]9___.on_normalized_lane = @{jx_kj_[a]_[b]_[c]_[e]_[kk]}@.eval[0] | next(veh___6[i]9___.on_normalized_lane) = @{jx_kj_[a]_[b]_[c]_[e]_[kk]}@.eval[0])
   & abs(2 * veh___6[i]9___.station_on_straight_route_[c]_to_[e] + 1 * next(veh___6[i]9___.station_on_straight_route_[c]_to_[e]) - 3 * @{jx_s_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < 3 * @{jx_s_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second_at_2_of_3 :=
   veh___6[i]9___.on_straight_route_[c]_to_[e] & next(veh___6[i]9___.on_straight_route_[c]_to_[e])
   & (veh___6[i]9___.on_normalized_lane = @{jx_kj_[a]_[b]_[c]_[e]_[kk]}@.eval[0] | next(veh___6[i]9___.on_normalized_lane) = @{jx_kj_[a]_[b]_[c]_[e]_[kk]}@.eval[0])
   & abs(1 * veh___6[i]9___.station_on_straight_route_[c]_to_[e] + 2 * next(veh___6[i]9___.station_on_straight_route_[c]_to_[e]) - 3 * @{jx_s_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst) < 3 * @{jx_s_r_[a]_[b]_[c]_[e]_[kk]}@.distanceWorldToEnvModelConst;
}@.for[[i], 0, @{NONEGOS - 1}@.eval]
}@.if[@{jx_factor_[a]_[b]_[c]_[e]}@.eval]
)@
@(
@{
@{
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first := FALSE;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second := FALSE;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first_at_1_of_3 := FALSE;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first_at_2_of_3 := FALSE;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second_at_1_of_3 := FALSE;
DEFINE veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second_at_2_of_3 := FALSE;
}@.for[[i], 0, @{NONEGOS - 1}@.eval]
}@.if[@{jx_factor_[a]_[b]_[c]_[e]}@.eval]
)@
}@*.if[@{
   @jx_lab = sqrt(((@{fixed_section_source_x_[b]}@.scriptVar[0]) - (@{fixed_section_source_x_[a]}@.scriptVar[0]) - (@{fixed_section_length_[a]}@.scriptVar[0]) * cos((@{fixed_section_angle_[a]}@.scriptVar[0]) / 180 * 3.14159265358979)) ** 2
      + ((@{fixed_section_source_y_[b]}@.scriptVar[0]) - (@{fixed_section_source_y_[a]}@.scriptVar[0]) - (@{fixed_section_length_[a]}@.scriptVar[0]) * sin((@{fixed_section_angle_[a]}@.scriptVar[0]) / 180 * 3.14159265358979)) ** 2);
   @jx_lce = sqrt(((@{fixed_section_source_x_[e]}@.scriptVar[0]) - (@{fixed_section_source_x_[c]}@.scriptVar[0]) - (@{fixed_section_length_[c]}@.scriptVar[0]) * cos((@{fixed_section_angle_[c]}@.scriptVar[0]) / 180 * 3.14159265358979)) ** 2
      + ((@{fixed_section_source_y_[e]}@.scriptVar[0]) - (@{fixed_section_source_y_[c]}@.scriptVar[0]) - (@{fixed_section_length_[c]}@.scriptVar[0]) * sin((@{fixed_section_angle_[c]}@.scriptVar[0]) / 180 * 3.14159265358979)) ** 2);
   @jx_pa = (@{fixed_section_angle_[a]}@.scriptVar[0]) / 180 * 3.14159265358979;
   @jx_pc = (@{fixed_section_angle_[c]}@.scriptVar[0]) / 180 * 3.14159265358979;
   @jx_cr = cos(jx_pa) * sin(jx_pc) - sin(jx_pa) * cos(jx_pc);
   @jx_w = VEHICLE_WIDTH / 100;
   @jx_perpendicular = jx_cr * jx_cr > 0.999;
   if (jx_perpendicular) {
      @jx_t_r_[a]_[b]_[c]_[e]_[kk] = (VEHICLE_LENGTH + jx_w) / 2;
      @jx_s_r_[a]_[b]_[c]_[e]_[kk] = (VEHICLE_LENGTH + jx_w) / 2;
   } else {
      @jx_t_r_[a]_[b]_[c]_[e]_[kk] = sqrt(VEHICLE_LENGTH * VEHICLE_LENGTH + jx_w * jx_w) / sqrt(jx_cr * jx_cr) + CROSSING_SAFETY_MARGIN;
      @jx_s_r_[a]_[b]_[c]_[e]_[kk] = jx_t_r_[a]_[b]_[c]_[e]_[kk];
   }
   @jx_ki_[a]_[b]_[c]_[e]_[kk] = trunc([kk] / (2 * NUM_TECHNICAL_LANES - 1));
   @jx_kj_[a]_[b]_[c]_[e]_[kk] = [kk] - jx_ki_[a]_[b]_[c]_[e]_[kk] * (2 * NUM_TECHNICAL_LANES - 1);
   @jx_pax = (@{fixed_section_source_x_[a]}@.scriptVar[0]) + (@{fixed_section_length_[a]}@.scriptVar[0]) * cos(jx_pa);
   @jx_pay = (@{fixed_section_source_y_[a]}@.scriptVar[0]) + (@{fixed_section_length_[a]}@.scriptVar[0]) * sin(jx_pa);
   @jx_pcx = (@{fixed_section_source_x_[c]}@.scriptVar[0]) + (@{fixed_section_length_[c]}@.scriptVar[0]) * cos(jx_pc);
   @jx_pcy = (@{fixed_section_source_y_[c]}@.scriptVar[0]) + (@{fixed_section_length_[c]}@.scriptVar[0]) * sin(jx_pc);
   @jx_q = NUMLANES * LANE_WIDTH / 100 / (2 * NUM_TECHNICAL_LANES);
   @jx_oa = jx_q * (NUM_TECHNICAL_LANES - 1 - jx_ki_[a]_[b]_[c]_[e]_[kk]);
   @jx_oc = jx_q * (NUM_TECHNICAL_LANES - 1 - jx_kj_[a]_[b]_[c]_[e]_[kk]);
   @jx_dx = jx_pcx - jx_oc * sin(jx_pc) - jx_pax + jx_oa * sin(jx_pa);
   @jx_dy = jx_pcy + jx_oc * cos(jx_pc) - jx_pay - jx_oa * cos(jx_pa);
   @jx_t_[a]_[b]_[c]_[e]_[kk] = (jx_dx * sin(jx_pc) - jx_dy * cos(jx_pc)) / jx_cr;
   @jx_s_[a]_[b]_[c]_[e]_[kk] = (jx_dx * sin(jx_pa) - jx_dy * cos(jx_pa)) / jx_cr;
   jx_t_[a]_[b]_[c]_[e]_[kk] > 0 - jx_t_r_[a]_[b]_[c]_[e]_[kk] && jx_t_[a]_[b]_[c]_[e]_[kk] < jx_lab + jx_t_r_[a]_[b]_[c]_[e]_[kk] && jx_s_[a]_[b]_[c]_[e]_[kk] > 0 - jx_s_r_[a]_[b]_[c]_[e]_[kk] && jx_s_[a]_[b]_[c]_[e]_[kk] < jx_lce + jx_s_r_[a]_[b]_[c]_[e]_[kk]
}@.eval]
}@**.for[[kk], 0, @{(2 * NUM_TECHNICAL_LANES - 1) ** 2 - 1}@.eval]
@{
@{
@{
DEFINE veh_[i]_on_[a]_to_[b]_and_veh_[j]_on_[c]_to_[e]_overlapping := FALSE
@{
   | (veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first & veh_[j]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second)
}@.for[[kk], 0, @{(2 * NUM_TECHNICAL_LANES - 1) ** 2 - 1}@.eval];
INVAR cnt = 0 | !veh_[i]_on_[a]_to_[b]_and_veh_[j]_on_[c]_to_[e]_overlapping;
-- Cars must not cross within a step either. Checked at 1/3 and 2/3 of linear motion, unless they already overlap (observed state).
TRANS veh_[i]_on_[a]_to_[b]_and_veh_[j]_on_[c]_to_[e]_overlapping | !(FALSE
@{
   | (veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first_at_1_of_3 & veh_[j]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second_at_1_of_3)
}@.for[[kk], 0, @{(2 * NUM_TECHNICAL_LANES - 1) ** 2 - 1}@.eval]);
TRANS veh_[i]_on_[a]_to_[b]_and_veh_[j]_on_[c]_to_[e]_overlapping | !(FALSE
@{
   | (veh_[i]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_first_at_2_of_3 & veh_[j]_crossing_[a]_[b]_[c]_[e]_lane_[kk]_second_at_2_of_3)
}@.for[[kk], 0, @{(2 * NUM_TECHNICAL_LANES - 1) ** 2 - 1}@.eval]);
}@.for[[j], 0, @{NONEGOS - 1}@.eval]
}@.for[[i], 0, @{NONEGOS - 1}@.eval]
}@.if[@{jx_factor_[a]_[b]_[c]_[e]}@.eval]
}@***.if[@{
   @jx_ok = [a] < [c] && MODEL_INTERSECTION_GEOMETRY;
   @jx_factor_[a]_[b]_[c]_[e] = (FACTORED_CROSSING_CHECKS && sin(((@{fixed_section_angle_[c]}@.scriptVar[0]) - (@{fixed_section_angle_[a]}@.scriptVar[0])) / 180 * 3.14159265358979) ** 2 > 0.999);
   @jx_p = (@{fixed_section_angle_[a]}@.scriptVar[0]) / 180 * 3.14159265358979;
   @jx_dx = (@{fixed_section_source_x_[b]}@.scriptVar[0]) - (@{fixed_section_source_x_[a]}@.scriptVar[0]) - (@{fixed_section_length_[a]}@.scriptVar[0]) * cos(jx_p);
   @jx_dy = (@{fixed_section_source_y_[b]}@.scriptVar[0]) - (@{fixed_section_source_y_[a]}@.scriptVar[0]) - (@{fixed_section_length_[a]}@.scriptVar[0]) * sin(jx_p);
   @jx_ok = jx_ok && @{is_section_[a]_fixed}@.scriptVar[0] && @{is_section_[b]_fixed}@.scriptVar[0]
      && @{is_section_[b]_certain_successor_of_section_[a]}@.scriptVar[0]
      && (@{fixed_section_angle_[a]}@.scriptVar[0]) == (@{fixed_section_angle_[b]}@.scriptVar[0])
      && (cos(jx_p) * jx_dy - sin(jx_p) * jx_dx) ** 2 < 0.0001 && cos(jx_p) * jx_dx + sin(jx_p) * jx_dy > 0;
   @jx_p = (@{fixed_section_angle_[c]}@.scriptVar[0]) / 180 * 3.14159265358979;
   @jx_dx = (@{fixed_section_source_x_[e]}@.scriptVar[0]) - (@{fixed_section_source_x_[c]}@.scriptVar[0]) - (@{fixed_section_length_[c]}@.scriptVar[0]) * cos(jx_p);
   @jx_dy = (@{fixed_section_source_y_[e]}@.scriptVar[0]) - (@{fixed_section_source_y_[c]}@.scriptVar[0]) - (@{fixed_section_length_[c]}@.scriptVar[0]) * sin(jx_p);
   @jx_ok = jx_ok && @{is_section_[c]_fixed}@.scriptVar[0] && @{is_section_[e]_fixed}@.scriptVar[0]
      && @{is_section_[e]_certain_successor_of_section_[c]}@.scriptVar[0]
      && (@{fixed_section_angle_[c]}@.scriptVar[0]) == (@{fixed_section_angle_[e]}@.scriptVar[0])
      && (cos(jx_p) * jx_dy - sin(jx_p) * jx_dx) ** 2 < 0.0001 && cos(jx_p) * jx_dx + sin(jx_p) * jx_dy > 0;
   jx_ok && sin(((@{fixed_section_angle_[c]}@.scriptVar[0]) - (@{fixed_section_angle_[a]}@.scriptVar[0])) / 180 * 3.14159265358979) ** 2 > 0.0001
}@.eval]
}@****.for[[e], 0, @{SECTIONS - 1}@.eval]
}@*****.for[[c], 0, @{SECTIONS - 1}@.eval]
}@******.for[[b], 0, @{SECTIONS - 1}@.eval]
}@*******.for[[a], 0, @{SECTIONS - 1}@.eval]



@{
-- >>> Car [i] <<<
ASSIGN
@{
@(
    @{init(veh___6[i]9___.time_since_last_lc) := 0;}@******.if[@{MIN_TIME_BETWEEN_LANECHANGES > 0}@.eval]
)@
@(
    init(veh___6[i]9___.time_since_last_lc) := min_time_between_lcs;       -- init with max value such that lane change is immediately allowed after start
    init(veh___6[i]9___.do_lane_change) := FALSE;
    init(veh___6[i]9___.abort_lc) := FALSE;
    init(veh___6[i]9___.lc_direction) := ActionDir____CENTER;
    init(veh___6[i]9___.lc_timer) := -1;
    init(veh___6[i]9___.change_lane_now) := 0;
    init(veh___6[i]9___.turn_signals) := ActionDir____CENTER;
)@
}@******.if[@{SIMPLE_LC}@.eval]

    init(veh___6[i]9___.prev_rel_pos) := 0;
@{
#if VFM_TASK7_PARKED_[i]
   INIT veh___6[i]9___.prev_abs_pos = 0;
   ASSIGN
#else
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
    init(veh___6[i]9___.prev_abs_pos) := 0;
@{#endif}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
    -- init(veh___6[i]9___.v) := @{MAXSPEEDNONEGO / 2}@.velocityWorldToEnvModelConst;
    @{-- init(veh___6[i]9___.a) := 0;}@******.if[@{!(EGOLESS)}@.eval]

@{
@(
   @{next(veh___6[i]9___.time_since_last_lc) := case
      veh___6[i]9___.time_since_last_lc < min_time_between_lcs : veh___6[i]9___.time_since_last_lc + 1;
      TRUE : 0;
   esac;}@******.if[@{MIN_TIME_BETWEEN_LANECHANGES > 0}@.eval]
)@
@(
    next(veh___6[i]9___.do_lane_change) := 
	    case 
        veh___6[i]9___.do_lane_change = FALSE & veh___6[i]9___.time_since_last_lc >= min_time_between_lcs: {TRUE, FALSE};
        veh___6[i]9___.do_lane_change = TRUE : case 
            -- between earliest and latest point in time, we can finish at any time, but we do not have to - nevertheless, we must occupy both lanes to do so and there cannot be an abort for finishing
            veh___6[i]9___.lc_timer >= complete_lane_change_earliest_after  & veh___6[i]9___.lc_timer < complete_lane_change_latest_after & veh___6[i]9___.lane_crossing & veh___6[i]9___.abort_lc = FALSE: {TRUE, FALSE};  
            veh___6[i]9___.lc_timer = complete_lane_change_latest_after & veh___6[i]9___.lane_crossing & veh___6[i]9___.abort_lc = FALSE: FALSE ;                     -- at the latest point in time, we definitely need to finish
            -- between earliest and latest point in time, we can finish the abort at any time, but we do not have to; only consider timing when occupying both lanes
            veh___6[i]9___.lc_timer >= abort_lane_change_complete_earliest_after & veh___6[i]9___.lc_timer < abort_lane_change_complete_latest_after & veh___6[i]9___.lane_crossing & veh___6[i]9___.abort_lc = TRUE: {TRUE, FALSE};
            veh___6[i]9___.lc_timer = abort_lane_change_complete_latest_after & veh___6[i]9___.lane_crossing & veh___6[i]9___.abort_lc = TRUE: FALSE;    -- at the latest point in time, we definitely need to finish the abort
            -- we are still completely on the source lane and shall abort -> just do so regardless of time constraint
            veh___6[i]9___.lc_timer >= 0 & veh___6[i]9___.abort_lc = TRUE & veh___6[i]9___.lane_single: FALSE; 
            TRUE : veh___6[i]9___.do_lane_change;                                                    -- at all other times, just hold value
        esac;
        TRUE: FALSE;
    esac;

    next(veh___6[i]9___.abort_lc) := case
        veh___6[i]9___.lc_timer > leave_src_lane_latest_after & veh___6[i]9___.lane_single: TRUE; -- we were not able to leave the source lane within the interval (because we were next to ego) -> we must abort
        next(veh___6[i]9___.do_lane_change) = TRUE & veh___6[i]9___.abort_lc = FALSE : {TRUE, FALSE};         -- if a lane change is ongoing, we can non-deterministically abort it
        veh___6[i]9___.abort_lc = TRUE & next(veh___6[i]9___.do_lane_change) = FALSE : FALSE;
        TRUE : veh___6[i]9___.abort_lc;
    esac;

    next(veh___6[i]9___.lc_direction) := case
        -- when we decide to do a lane change, choose direction based on what is allowed and store this value throughout the lc procedure as a reference
        veh___6[i]9___.do_lane_change = FALSE & next(veh___6[i]9___.do_lane_change) = TRUE & veh___6[i]9___.lane_min : ActionDir____LEFT;
        veh___6[i]9___.do_lane_change = FALSE & next(veh___6[i]9___.do_lane_change) = TRUE & veh___6[i]9___.lane_max : ActionDir____RIGHT;
        veh___6[i]9___.do_lane_change = FALSE & next(veh___6[i]9___.do_lane_change) = TRUE : {ActionDir____LEFT, ActionDir____RIGHT};
        -- when the lane change is finished, set back to none
        veh___6[i]9___.do_lane_change = TRUE & next(veh___6[i]9___.do_lane_change) = FALSE : ActionDir____CENTER;
        TRUE: veh___6[i]9___.lc_direction;
    esac;

    next(veh___6[i]9___.turn_signals) := case
        -- when we decide to do a lane change, set indicators according to chosen lc_direction
        veh___6[i]9___.do_lane_change = FALSE & next(veh___6[i]9___.do_lane_change) = TRUE: next(veh___6[i]9___.lc_direction);
        -- turn off once we have left the source lane (ok? or should we turn off only after reaching the target lane?)
        veh___6[i]9___.do_lane_change = TRUE & veh___6[i]9___.lane_single & next(veh___6[i]9___.lane_crossing) : ActionDir____CENTER;
        veh___6[i]9___.lane_single & next(veh___6[i]9___.abort_lc) = TRUE : ActionDir____CENTER;
        TRUE: veh___6[i]9___.turn_signals;
    esac;

    next(veh___6[i]9___.lc_timer) := case                                                                  -- IMPORTANT: Order of cases is exploitet here!!
        veh___6[i]9___.lc_timer = -1 & veh___6[i]9___.do_lane_change = FALSE & next(veh___6[i]9___.do_lane_change) = TRUE & veh___6[i]9___.abort_lc = FALSE : 0;   -- on the rising edge, set time to 0 and activate
        veh___6[i]9___.lc_timer >= 0 & veh___6[i]9___.lane_single & next(veh___6[i]9___.lane_crossing): 0;                         -- reset counter to 0 when crossing the lane marker to leave source lane
        veh___6[i]9___.lc_timer >= 0 & next(veh___6[i]9___.do_lane_change) = FALSE : -1;                                  -- reset running counter to 0 once the lane change is complete
        veh___6[i]9___.lc_timer >= 0 & veh___6[i]9___.abort_lc = FALSE & next(veh___6[i]9___.abort_lc) = TRUE : 0;                                  -- reset counter to 0 when abort happens
        veh___6[i]9___.lc_timer >= 0 & veh___6[i]9___.lc_timer < complete_lane_change_latest_after : veh___6[i]9___.lc_timer + 1;               -- while we are still changing lanes, increment counter
        TRUE: veh___6[i]9___.lc_timer;                                                                     -- keep counter at its value in all other cases
    esac;

    next(veh___6[i]9___.time_since_last_lc) := case
        veh___6[i]9___.do_lane_change = TRUE & next(veh___6[i]9___.do_lane_change) = FALSE: 0;            -- activate timer when lane change finishes
        veh___6[i]9___.time_since_last_lc >= 0 & veh___6[i]9___.time_since_last_lc < min_time_between_lcs: veh___6[i]9___.time_since_last_lc + 1;    -- increment until threshold is reached, saturate at the threshold (-> else condition)
        veh___6[i]9___.do_lane_change = FALSE & next(veh___6[i]9___.do_lane_change) = TRUE: -1;           -- deactivate timer when new lane change starts
        TRUE: veh___6[i]9___.time_since_last_lc;                                           -- this clause also keeps the var at max value once the max value has been reached
    esac;

    next(veh___6[i]9___.change_lane_now) := case
        veh___6[i]9___.lc_timer >= 0: {0, 1};      -- choose non-deterministically that we either do change or do not change the lane now
        TRUE: 0;
    esac;
)@
}@******.if[@{SIMPLE_LC}@.eval]


    -- update position (directly feed-through new velocity)
    next(veh___6[i]9___.prev_rel_pos) := veh___6[i]9___.rel_pos;
@{
#if VFM_TASK7_PARKED_[i]
   TRANS next(veh___6[i]9___.prev_abs_pos) = veh___6[i]9___.abs_pos;
#else
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
    next(veh___6[i]9___.prev_abs_pos) := veh___6[i]9___.abs_pos;
@{#endif}@******.if[@{UCD_COMPACT_ENCODING}@.eval]

DEFINE
    veh___6[i]9___.current_seclet_length := case
       @{
          veh___6[i]9___.is_on_sec_[sec2] = 1 : section_[sec2]_end;
          @{
            @{
               @{veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 1 & veh___6[i]9___.lane_[lane] : arclength_from_sec_[sec]_to_sec_[sec2]_on_lane_[lane];}@.if[@{[sec] != [sec2]}@.eval]
            }@*.for[[lane], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
          }@**.for[[sec], 0, @{SECTIONS - 1}@.eval]
       }@***.for[[sec2], 0, @{SECTIONS - 1}@.eval]
          TRUE : -1;
    esac;

    veh___6[i]9___.next_seclet_length := next(veh___6[i]9___.current_seclet_length); 

DEFINE
   veh___6[i]9___.will_arrive_at_next_seclet_in_next_cycle := veh___6[i]9___.next_abs_pos > veh___6[i]9___.current_seclet_length;
   veh___6[i]9___.will_arrive_at_previous_seclet_in_next_cycle := veh___6[i]9___.next_abs_pos < 0;

VAR veh___6[i]9___.has_arrived_at_next_seclet_in_last_cycle : boolean;
VAR veh___6[i]9___.has_arrived_at_previous_seclet_in_last_cycle : boolean;

ASSIGN 
next(veh___6[i]9___.has_arrived_at_next_seclet_in_last_cycle) := veh___6[i]9___.will_arrive_at_next_seclet_in_next_cycle;
init(veh___6[i]9___.has_arrived_at_next_seclet_in_last_cycle) := FALSE;

next(veh___6[i]9___.has_arrived_at_previous_seclet_in_last_cycle) := veh___6[i]9___.will_arrive_at_previous_seclet_in_next_cycle;
init(veh___6[i]9___.has_arrived_at_previous_seclet_in_last_cycle) := FALSE;

@{
TRANS veh___6[i]9___.will_arrive_at_next_seclet_in_next_cycle -> 
   (
    @{
      (
         (
            (veh_[j]_and_veh_[i]_on_same_seclet & veh_[j]_and_veh_[i]_laterally_overlapping -> veh___6[i]9___.abs_pos > veh___6[j]9___.abs_pos) &
            (
               veh___6[j]9___.will_arrive_at_previous_seclet_in_next_cycle -> ( -- Avoid jumping over each other when going in different directions on seclet border.
                  (next(veh___6[i]9___.on_straight_section) >= 0 -> next(veh___6[i]9___.on_straight_section) != veh___6[j]9___.on_straight_section) 
                  & (next(veh___6[j]9___.on_straight_section) >= 0 -> next(veh___6[j]9___.on_straight_section) != veh___6[i]9___.on_straight_section)
               )
            )  
         )
      )
    }@*.forExcept[[j], 0, @{NONEGOS - 1}@.eval, 1, &, [i]]
   )
   ;

INVAR veh___6[i]9___.has_arrived_at_next_seclet_in_last_cycle -> 
   (
    @{
      (veh_[j]_and_veh_[i]_on_same_seclet & veh_[j]_and_veh_[i]_laterally_overlapping -> veh___6[i]9___.abs_pos < veh___6[j]9___.abs_pos)
    }@*.forExcept[[j], 0, @{NONEGOS - 1}@.eval, 1, &, [i]]
   )
   ;

TRANS veh___6[i]9___.will_arrive_at_previous_seclet_in_next_cycle -> 
   (
    @{
      (veh_[j]_and_veh_[i]_on_same_seclet & veh_[j]_and_veh_[i]_laterally_overlapping -> veh___6[i]9___.abs_pos < veh___6[j]9___.abs_pos)
    }@*.forExcept[[j], 0, @{NONEGOS - 1}@.eval, 1, &, [i]]
   )
   ;

INVAR veh___6[i]9___.has_arrived_at_previous_seclet_in_last_cycle -> 
   (
    @{
      (veh_[j]_and_veh_[i]_on_same_seclet & veh_[j]_and_veh_[i]_laterally_overlapping -> veh___6[i]9___.abs_pos > veh___6[j]9___.abs_pos)
    }@*.forExcept[[j], 0, @{NONEGOS - 1}@.eval, 1, &, [i]]
   )
   ;
}@.if[@{NONEGOS > 1}@.eval]

@{
#if VFM_TASK7_PARKED_[i]
TRANS next(veh___6[i]9___.abs_pos) = case
#else
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
ASSIGN
   next(veh___6[i]9___.abs_pos) := case
@{#endif}@******.if[@{UCD_COMPACT_ENCODING}@.eval]
          veh___6[i]9___.will_arrive_at_next_seclet_in_next_cycle : veh___6[i]9___.next_abs_pos - veh___6[i]9___.current_seclet_length;
          veh___6[i]9___.will_arrive_at_previous_seclet_in_next_cycle : veh___6[i]9___.next_abs_pos + veh___6[i]9___.next_seclet_length;
          TRUE : veh___6[i]9___.next_abs_pos;
    esac;

    -- update velocity (directly feed-through newly chosen accel)
@{
@(
   INVAR a_min <= a_max;
   TRANS next(veh___6[i]9___.v) >= @{@(veh___6[i]9___.v + a_min)@@(min(veh___6[i]9___.v + a_min, max_vel))@}@*.if[@{MINACCELNONEGO <= 0}@.eval]
      & next(veh___6[i]9___.v) <= @{@(veh___6[i]9___.v + a_max)@@(max(veh___6[i]9___.v + a_max, -max_vel))@}@*.if[@{MAXACCELNONEGO >= 0}@.eval];
   ASSIGN
)@
@(
   next(veh___6[i]9___.v) := min(max(veh___6[i]9___.v + veh___6[i]9___.a, -max_vel), max_vel);
)@
}@******.if[@{UCD_COMPACT_ENCODING}@.eval]

    -- ############ IDEA ###########
    -- Set future road either to 1/0 if it is clear we will end or not end up there, or to {0, 1} whenever there IS a connection,
    -- but we are not sure if there might be another one. Together with the INVAR that makes it sum up to 1,
    -- we are sure that exactly one will be chosen.
    -- ########## EO IDEA #########

    -- ### Future pos is straight section ###
       @{
         @{
         next(veh___6[i]9___.is_on_sec_[sec2]) := case
             @{@{ -- TODO: Only add case if lane allows traversal in that direction
                @{@{section_[sec2]_end > 0 &}@******.if[@{ALLOW_ZEROLENGTH_SECTIONS}@.eval] veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 1 & veh___6[i]9___.lane_[lane] & veh___6[i]9___.next_abs_pos > arclength_from_sec_[sec]_to_sec_[sec2]_on_lane_[lane] : 1;}@.if[@{[sec] != [sec2]}@.eval]
                @{@{section_[sec2]_end > 0 &}@******.if[@{ALLOW_ZEROLENGTH_SECTIONS}@.eval] veh___6[i]9___.is_traversing_from_sec_[sec2]_to_sec_[sec] = 1 & veh___6[i]9___.lane_[lane] & veh___6[i]9___.next_abs_pos < 0 : 1;}@.if[@{[sec] != [sec2]}@.eval]
             }@*.for[[lane], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
          }@**.for[[sec], 0, @{SECTIONS - 1}@.eval]
             veh___6[i]9___.is_on_sec_[sec2] = 1 & (veh___6[i]9___.next_abs_pos > section_[sec2]_end | veh___6[i]9___.next_abs_pos < 0) : 0;
             TRUE : veh___6[i]9___.is_on_sec_[sec2];
          esac;
         }@.if[@{nonego_on_sec_alive_[i]_[sec2]}@.scriptVar]
       }@***.for[[sec2], 0, @{SECTIONS - 1}@.eval]
    
    -- ## Future pos is curved junction ##
    -- TODO: There is quite some double code between the "{0, 1}" cases. It might be more efficient to merge them into a single case.
       @{@{
             @{
                next(veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2]) := case
                   -- Regular switch from end of straight section to one of subsequential junctions.
                   @{  -- TODO: Only add case if lane allows traversal in that direction
                      veh___6[i]9___.is_on_sec_[sec] = 1 & outgoing_connection_[con]_of_section_[sec] = [sec2] & veh___6[i]9___.next_abs_pos > section_[sec]_end : {0, 1};
                      veh___6[i]9___.is_on_sec_[sec2] = 1 & outgoing_connection_[con]_of_section_[sec] = [sec2] & veh___6[i]9___.next_abs_pos < 0 : {0, 1};
                   }@*.for[[con], 0, @{MAXOUTGOINGCONNECTIONS-1}@.eval]

                   @{@{@{
                      -- Jump over "zero-length" sections.
                      @{  -- TODO: Case for negative speed missing. Only add case if lane allows traversal in that direction
                      veh___6[i]9___.is_traversing_from_sec_[sec3]_to_sec_[sec] = 1 & veh___6[i]9___.lane_[lane] & veh___6[i]9___.next_abs_pos > arclength_from_sec_[sec3]_to_sec_[sec]_on_lane_[lane]
                          & section_[sec]_end = 0 & (@{outgoing_connection_[con]_of_section_[sec] = 0}@*.for[[con], 0, @{MAXOUTGOINGCONNECTIONS-1}@.eval, 1, |]) : {0, 1};
                      }@.if[@{[sec3] != [sec]}@.eval]
                   }@**.for[[sec3], 0, @{SECTIONS - 1}@.eval]
                   }@.if[@{ALLOW_ZEROLENGTH_SECTIONS}@******.eval]

                      veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 1 & veh___6[i]9___.lane_[lane] & (veh___6[i]9___.next_abs_pos > arclength_from_sec_[sec]_to_sec_[sec2]_on_lane_[lane] | veh___6[i]9___.next_abs_pos < 0) : 0; -- Leave this junction when passed over the end.
                   }@***.for[[lane], 0, @{NUM_TECHNICAL_LANES - 1}@.eval]
                   TRUE : veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2]; -- Stay on this junction as long as not passed over the end.
                esac;
             }@.if[@{nonego_con_alive_[i]_[sec]_[sec2]}@.scriptVar]
             }@****.for[[sec], 0, @{SECTIONS - 1}@.eval]
       }@*****.for[[sec2], 0, @{SECTIONS - 1}@.eval]

    @{
       @{
          @{@{
             @(
          INVAR veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 1 -> veh___6[i]9___.lane_single;
          -- An observed overspeed on a connector must decrease until it reaches the limit. A connector may only be entered
          -- with overspeed if it is unavoidable, i.e., after nothing but full braking since the observed state.
          VAR veh___6[i]9___.only_full_braking_[sec]_to_[sec2] : boolean;
          ASSIGN init(veh___6[i]9___.only_full_braking_[sec]_to_[sec2]) := TRUE;
          next(veh___6[i]9___.only_full_braking_[sec]_to_[sec2]) := veh___6[i]9___.only_full_braking_[sec]_to_[sec2] & next(veh___6[i]9___.v) = veh___6[i]9___.v + a_min;
          TRANS next(veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2]) = 1 ->
             (next(veh___6[i]9___.v) <= @{connector_max_speed_[sec]_[sec2]}@.scriptVar.velocityWorldToEnvModelConst
              | (veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 1
                 & veh___6[i]9___.v > @{connector_max_speed_[sec]_[sec2]}@.scriptVar.velocityWorldToEnvModelConst
                 & next(veh___6[i]9___.v) < veh___6[i]9___.v)
              | (veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 0 & next(veh___6[i]9___.only_full_braking_[sec]_to_[sec2])));
             )@
             @(
          INVAR (veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2] = 1) -> (veh___6[i]9___.v <= @{20}@.velocityWorldToEnvModelConst & veh___6[i]9___.lane_single);
             )@
          }@******.if[@{UCD && UCD_EXP_NUM == 11}@.eval]
          }@.if[@{nonego_con_alive_[i]_[sec]_[sec2]}@.scriptVar]
          @{TRANS next(veh___6[i]9___.is_traversing_from_sec_[sec]_to_sec_[sec2]) = 1 -> next(veh___6[i]9___.lane_single);}@.if[@{nonego_con_alive_[i]_[sec]_[sec2]}@.scriptVar]
       }@**.for[[sec], 0, @{SECTIONS - 1}@.eval]
    }@***.for[[sec2], 0, @{SECTIONS - 1}@.eval]
}@****.for[[i], 0, @{NONEGOS - 1}@.eval]

@{

-- >>> Car [i] <<<
@{-- Do not start on zero-length section
@{
   INIT section_[sec]_end = 0 -> veh___6[i]9___.is_on_sec_[sec] = 0;
}@*.for[[sec], 0, @{SECTIONS - 1}@.eval]
}@******.if[@{ALLOW_ZEROLENGTH_SECTIONS}@.eval]

@{
TRANS
    case
        -- the timer is within the interval where we may leave our source lane, we may transition to any neighbor lane but we do not have to (current lane is also allowed for next state)
        veh___6[i]9___.lc_timer >= leave_src_lane_earliest_after & veh___6[i]9___.lc_timer < leave_src_lane_latest_after & veh___6[i]9___.lane_single & !veh___6[i]9___.abort_lc & !next(veh___6[i]9___.abort_lc): 
        case 
            veh___6[i]9___.lc_direction = ActionDir____LEFT & !veh___6[i]9___.lane_max @{& !(ego.left_of_veh_[i]_lane & (next(veh___6[i]9___.rel_pos) > min_dist_long & next(veh___6[i]9___.rel_pos) < abs(min_dist_long) + veh_length))}@******.if[@{!(EGOLESS)}@.eval] : next(veh___6[i]9___.change_lane_now) = 0 ? veh___6[i]9___.lane_unchanged : veh___6[i]9___.lane_move_up;
            veh___6[i]9___.lc_direction = ActionDir____RIGHT & !veh___6[i]9___.lane_min @{& !(ego.right_of_veh_[i]_lane & (next(veh___6[i]9___.rel_pos) > min_dist_long & next(veh___6[i]9___.rel_pos) < abs(min_dist_long) + veh_length))}@******.if[@{!(EGOLESS)}@.eval] : next(veh___6[i]9___.change_lane_now) = 0 ? veh___6[i]9___.lane_unchanged : veh___6[i]9___.lane_move_down;
            TRUE : veh___6[i]9___.lane_unchanged;
        esac;
        -- at the latest point in time, we need to leave the source lane if we have not already
        veh___6[i]9___.lc_timer = leave_src_lane_latest_after & veh___6[i]9___.lane_single: 
        case
                veh___6[i]9___.lc_direction = ActionDir____LEFT & !veh___6[i]9___.lane_max @{& !(ego.left_of_veh_[i]_lane & (next(veh___6[i]9___.rel_pos) > min_dist_long & next(veh___6[i]9___.rel_pos) < abs(min_dist_long) + veh_length))}@******.if[@{!(EGOLESS)}@.eval] : veh___6[i]9___.lane_move_up; 
                veh___6[i]9___.lc_direction = ActionDir____RIGHT & !veh___6[i]9___.lane_min @{& !(ego.right_of_veh_[i]_lane & (next(veh___6[i]9___.rel_pos) > min_dist_long & next(veh___6[i]9___.rel_pos) < abs(min_dist_long) + veh_length))}@******.if[@{!(EGOLESS)}@.eval] : veh___6[i]9___.lane_move_down;
                TRUE : veh___6[i]9___.lane_unchanged;
        esac;
        -- lane change is finished in the next step (time conditions are checked at do_lane_change), set state to target lane (we must be on two lanes right now)
        veh___6[i]9___.lc_timer > 0 & next(veh___6[i]9___.do_lane_change) = FALSE & veh___6[i]9___.lane_crossing & !veh___6[i]9___.abort_lc & !next(veh___6[i]9___.abort_lc) : 
        case  
            veh___6[i]9___.lc_direction = ActionDir____LEFT & !veh___6[i]9___.lane_max : veh___6[i]9___.lane_move_up; 
            veh___6[i]9___.lc_direction = ActionDir____RIGHT & !veh___6[i]9___.lane_min : veh___6[i]9___.lane_move_down;
            TRUE : veh___6[i]9___.lane_unchanged;
        esac;
        -- there is an abort running and it is finished in the next step (time conditions are checked at do_lane_change), set state back to source lane (we must be on two lanes right now)
        veh___6[i]9___.lc_timer > 0 & !next(veh___6[i]9___.do_lane_change) & veh___6[i]9___.lane_crossing & veh___6[i]9___.abort_lc: 
        case
            veh___6[i]9___.lc_direction = ActionDir____LEFT & !veh___6[i]9___.lane_min: veh___6[i]9___.lane_move_down ;   
            veh___6[i]9___.lc_direction = ActionDir____RIGHT & !veh___6[i]9___.lane_max: veh___6[i]9___.lane_move_up;
            TRUE : veh___6[i]9___.lane_unchanged;
        esac;
        TRUE: veh___6[i]9___.lane_unchanged;                                      -- hold current value in all other cases
    esac;
}@******.if[@{!SIMPLE_LC}@.eval]

}@**.for[[i], 0, @{NONEGOS - 1}@.eval]

@{
INVAR veh___6[i]9___.v <= 0;
}@.for[[i], @{BACKWARD_DRIVING_CAR_IDS}@.printHeap]

@{
INVAR veh___6[i]9___.v >= 0;
}@.for[[i], @{FORWARD_DRIVING_CAR_IDS}@.printHeap]


--------------------------------------------------------
-- End: Non-ego Spec 
--------------------------------------------------------
