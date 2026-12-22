@{@{@(-- Found variable #0# with value @{#0#}@*******.eval during generation of EnvModel (default would be #1#).)@
    @(-- Undeclared variable #0# found during generation of EnvModel. Setting to default value #1#. @{@#0# = #1#}@********.eval.nil)@
}@*********.if[@{#0#}@.vfm_variable_declared]}@**********.newMethod[defaultValue, 1]

@{@{@(@{@{Value of string variable #0# contains spaces, which is forbidden. (The caching regex cannot handle it. TODO: Fix!)
}@.errorPrint}@*.if[@{#0#}@.printHeap.containsWhiteSpace]-- Found variable #0# with value @{#0#}@*******.printHeap during generation of EnvModel (default would be #1#).)@
    @(-- Undeclared variable #0# found during generation of EnvModel. Setting to default value #1#. @{#1#}@********.stringToHeap[#0#].nil)@
}@*********.if[@{#0#}@.vfm_variable_declared]}@**********.newMethod[defaultValueString, 1]

@{@{-- Creating convenience variables for #0# (plural suffix s required!) with mapping #1#
	@{
		@{#0#}@***.setScriptVar[base_name, force]
		@{@{#0#}@***.toLowerCase}@***.setScriptVar[name_array, force]
		@{@{#0#}@***.toLowerCase.substr[0, @{@{#0#}@***.strsize - 1}@***.eval]}@***.setScriptVar[name_var, force]
	}@.nil

   -- @{@{@{base_name}@***.scriptVar}@***.printHeap}@***.setScriptVar[@{name_array}@***.scriptVar]
   -- @{@{@{base_name}@***.scriptVar}@***.printHeap}@***.size.setScriptVar[@{name_array}@***.scriptVar@{_size}@]

   @{
   @{@{
	@(
   -- @{@{@{name_array}@.scriptVar}@.scriptVar.at[[id]].at[1]}@.setScriptVar[@{name_var}@.scriptVar@{_@{#1#}@.at[[id]]}@] (map element)
	)@
	@(
   -- @{@{@{name_array}@.scriptVar}@.scriptVar.at[[id]].eval}@.setScriptVar[@{name_var}@.scriptVar@{_@{#1#}@.at[[id]]}@]
	)@
   }@*.if[@{name_array}@.scriptVar.scriptVar.isMap]
	}@**.for[[id], 0, @{@{@{name_array}@.scriptVar}@.scriptVar.size - 1}@.eval]
	}@***.if[@{#1#}@.strNempty].if[@{@{@{name_array}@.scriptVar}@.scriptVar.size > 0}@.eval]
}@.removeBlankLines}@**********.newMethod[ConvenienceVars2, 1]

@{
	@{@([i])@}@.for[[i], 0, @{#0# - 1}@.eval]
}@**********.newMethod[SequentialVec, 0]

@{@{#0#}@.ConvenienceVars2[@{#0#}@.printHeap.size.SequentialVec]}@**********.newMethod[ConvenienceVars, 0]

-- Note that the below exact formulation is used in regex for caching. 
-- Do not change...

@{VFM_PREPROCESSOR}@*******.defaultValueString[EMPTY_PREPROCESSOR]        -- Evaluated before the EnvModel is generated, can define variables etc.

-- Preprocessor evaluation: @{VFM_PREPROCESSOR}@*******.printHeap = @{VFM_PREPROCESSOR}@*******.printHeap.eval

-- Global options
@{SCENGEN_MODE}@*******.defaultValue[false]

-- Parametrization of road topology features
@{NUMLANES}@*******.defaultValue[3]                       -- Maximum number of lanes a road SEGMENT can have
@{SEGMENTS}@*******.defaultValue[4]                       -- Number of segments per straight road SECTION with flexible length and NUMLANES
@{SEGMENTSMINLENGTH}@*******.defaultValue[30]         
@{SECTIONS}@*******.defaultValue[3]                       -- Number of straight road SECTIONS which form a road network
@{SECTIONSMAXLENGTH}@*******.defaultValue[150]
@{SECTIONSMINLENGTH}@*******.defaultValue[50]
@{ALLOW_ZEROLENGTH_SECTIONS}@*******.defaultValue[true]
@{ANGLEGRANULARITY}@*******.defaultValue[45]              -- Only every n-th angle (DEG) can be used between two sections at connection points (zero degrees is straight ahead)
@{MAXOUTGOINGCONNECTIONS}@*******.defaultValue[3]         -- Maximum number of successors a straight road may have
@{MINDISTCONNECTIONS}@*******.defaultValue[20]            -- The minimal "X" variable when going from the drain of one road to the source of a connected one
@{MAXDISTCONNECTIONS}@*******.defaultValue[50]            -- The maximal "X" variable when going from the drain of one road to the source of a connected one
@{MAXDISTENDPOINTS}@*******.defaultValue[5]               -- Two end points must be at least this apart (approximated by maxvar method)
@{MIN_TURNING_RADIUS}@*******.defaultValue[0]             -- In m. Connector Beziers must not curve tighter than this (via a per-angle lower bound on the connection distance). 0 = off.
@{MODEL_INTERSECTION_GEOMETRY}@*******.defaultValue[true] -- If the length of the junctions is calculated subject to connections etc. (Makes calculation slow, but needed at least for multi-lane road networks.)
@{OBSTACLE_CONNECTOR_SUBDIVISIONS}@*******.defaultValue[2] -- Connector-vs-obstacle check: number K of sub-arcs the connector Bezier is split into; the control-point box of each sub-arc must miss the obstacle. Never misses a collision; over-pruning shrinks ~1/K^2 towards the exact curve, but solving gets much slower (K=4 was ~2-5x slower than K=2).
@{REACHABILITY_ONLY}@*******.defaultValue[false] -- If set, replaces the driving-dynamics model with a static section-graph reachability query (source sec 0 -> target sec 1). Keeps vehicle initial states, drops driving transitions, emits reachability DEFINEs + SPEC. When unset, no reachability vars are generated.
@{PARK_IN_FORWARD}@*******.defaultValue[true]   -- (REACHABILITY_ONLY) Accept reaching the target section entering it FORWARD (nose-in).
@{PARK_IN_BACKWARD}@*******.defaultValue[true]  -- (REACHABILITY_ONLY) Accept reaching the target section entering it BACKWARD (backed-in). Both true = either direction.
@{PARK_MOVES}@*******.defaultValue[0]           -- (REACHABILITY_ONLY) If > 0, the target must be reached within this many moves (move = drive in one gear, i.e., gear changes + 1). 0 = unlimited.

-- Parameters for ego and non-ego vehicles (vehicle length is below in LC section)
@{EGOLESS}@*******.defaultValue[false]
@{UCD}@*******.defaultValue[false]
@{UCD_EXP_NUM}@*******.defaultValue[-1]
@{UCD_COMPACT_ENCODING}@*******.defaultValue[false]
@{FACTORED_CROSSING_CHECKS}@*******.defaultValue[false]
@{COMPACT_LOCATION_STATE}@*******.defaultValue[false]    -- Model only the locations non-egos can occupy: location flags of connections certainly absent from the fixed road graph and, per car, of sections outside NONEGO_ALLOWED_SECTIONS are constant 0 (no variables, rules or constraints), and cars without a common section are never on the same seclet. Requires ALLOW_ZEROLENGTH_SECTIONS = false.
@{FINITE_LANE_COORDINATE}@*******.defaultValue[false]   -- UCD_COMPACT_ENCODING only: declare the lane coordinate with its finite range instead of an unbounded integer plus bounds.
@{UCD_JUNCTION_TURN_MAX_SPEED}@*******.defaultValue[20]   -- UCD_EXP_NUM 11 only: speed limit in m/s on connectors between sections of different angles (turns); straight connectors keep 20.
@{NONEGOS}@*******.defaultValue[5]
@{LEFTLC}@*******.defaultValue[true]
@{RIGHTLC}@*******.defaultValue[false]
@{KEEPEGOFIXEDTOLANE}@*******.defaultValue[false]
@{VIPER}@*******.defaultValue[false]
@{LONGCONTROL}@*******.defaultValue[true]
@{DEBUG}@*******.defaultValue[true]
@{MAXSPEEDEGO}@*******.defaultValue[34]
@{MAXSPEEDNONEGO}@*******.defaultValue[70]
@{UCD_MIN_VELOCITY_TO_ALLOW_LC}@*******.defaultValue[5] -- Only works with simple LC. TODO: Use for non-UCD, too?
@{MINACCELEGO}@*******.defaultValue[-8]
@{MAXACCELEGO}@*******.defaultValue[2]
@{MINACCELNONEGO}@*******.defaultValue[-8]
@{MAXACCELNONEGO}@*******.defaultValue[6]
@{MIN_TIME_BETWEEN_LANECHANGES}@*******.defaultValue[2]
@{SAFETY_DISTANCE_FACTOR_NONEGO}@*******.defaultValue[0.4] -- The factor to multiply the "halber Tacho" safety distance with (one decimal precision).
@{CROSSING_SAFETY_MARGIN}@*******.defaultValue[1]        -- In m. Extra clearance two non-egos keep from the crossing point of their lanes when on crossing straight connectors.
@{MAXEGOVISRANGE}@*******.defaultValue[250]
@{CLOSEFRONTDIST}@*******.defaultValue[10]
@{CALCULATE_LEFT_GAP}@*******.defaultValue[true]
@{CALCULATE_CENTER_GAP}@*******.defaultValue[true]
@{CALCULATE_RIGHT_GAP}@*******.defaultValue[true]
@{CALCULATE_RIGHT_GAP_REAR}@*******.defaultValue[true] -- Flag to leave out the rear/right gap when not needed, even when right gap is calculated.
@{LONGDISTMAX}@*******.defaultValue[300]         -- This is the max distance to the front and back of ego.
@{INITPOSRANGENONEGOS}@*******.defaultValue[100]  -- Range to front where non-egos can be positioned initially. (TODO: Should be replaced by length of resp. section.)
@{CLOSETOEGOPAR}@*******.defaultValue[80]
@{TIMESCALING}@*******.defaultValue[1000]        -- nondimensionalization constant for time, in milliseconds
@{DISTANCESCALING}@*******.defaultValue[1000]    -- nondimensionalization constant for distance, in millimeters
@{GEOMETRYSCALING}@*******.defaultValue[1000]    -- nondimensionalization constant for the static x/y section geometry (coordinates, connection distances, obstacles), in millimeters

@{LANES_MAX_SPEEDS}@*******.defaultValueString[@(70)@@(70)@@(70)@@(70)@@(70)@@(70)@@(70)@@(70)@@(70)@]
@{LANES_MIN_SPEEDS}@*******.defaultValueString[@(0)@@(0)@@(0)@@(0)@@(0)@@(0)@@(0)@@(0)@@(0)@]
@{FORWARD_DRIVING_CAR_IDS}@*******.defaultValueString[@{}@]   -- Strictly forward-driving, cannot have negative velocity.
@{BACKWARD_DRIVING_CAR_IDS}@*******.defaultValueString[@{}@]  -- Strictly backward-driving, cannot have positive velocity.

-- ## Limiting degrees of freedom at COMPILE TIME for better performance ##
--   Place sections to predefined x/y/angle. Has to be "possible" wrt. to angle granularity etc.
--   CAUTION: Qua contract, section 0 needs to sit on 0/0/0. This has to be ensured here, there is no hardcoding anymore.
@{FIXED_SECTION_IDs}@*******.defaultValueString[@(0)@]        -- These sections are placed exactly as defined below...
@{FIXED_SECTION_SOURCE_Xs}@*******.defaultValueString[@(0)@]  -- They have NO degree of freedom...
@{FIXED_SECTION_SOURCE_Ys}@*******.defaultValueString[@(0)@]  -- Omitting all the other possibilities reduces the state space...
@{FIXED_SECTION_ANGLEs}@*******.defaultValueString[@(0)@]     -- by an immense amount.
@{FIXED_SECTION_LENGTHs}@*******.defaultValueString[@(100)@]  -- TODO: Might want to have fixed sections with free lengths (part. 0).
@{FIXED_SECTION_CONNECTORS}@*******.defaultValueString[@{}@]
@{NONEGO_ALLOWED_SECTIONS}@*******.defaultValueString[@{}@]   -- Only used with COMPACT_LOCATION_STATE. Optional map car id -> list of section ids (same nesting as FIXED_SECTION_CONNECTORS): the sections this non-ego can ever occupy. Cars without an entry may use all sections. A car observed outside its sections has no initial state, so such a query is infeasible.

@{RECT_OBSTACLES_TL_Xs}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_TL_Ys}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_BR_Xs}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_BR_Ys}@*******.defaultValueString[@{}@]
-- Free obstacles: per-obstacle translation range (m) of the box above, chosen by the MC on a RECT_OBSTACLES_SHIFT_STEP grid.
-- Either empty (all obstacles fixed) or one entry per obstacle; min == max (in x and y) keeps an obstacle fixed.
@{RECT_OBSTACLES_SHIFT_MIN_Xs}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_SHIFT_MAX_Xs}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_SHIFT_MIN_Ys}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_SHIFT_MAX_Ys}@*******.defaultValueString[@{}@]
-- Same for growing/shrinking (m, on the same grid): the bottom-right corner moves by (grow_w, grow_h) relative to the top-left one.
@{RECT_OBSTACLES_GROW_MIN_Ws}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_GROW_MAX_Ws}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_GROW_MIN_Hs}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_GROW_MAX_Hs}@*******.defaultValueString[@{}@]
-- Workspace (e.g. the parking lot) as @(min_x)@@(min_y)@@(max_x)@@(max_y)@ in m: all sections must stay inside. Empty = unbounded.
@{WORKSPACE_BOUNDs}@*******.defaultValueString[@{}@]
@{RECT_OBSTACLES_SHIFT_STEP}@*******.defaultValue[1]

@{FIXED_SECTION_IDs}@*******.ConvenienceVars
@{FIXED_SECTION_SOURCE_Xs}@*******.ConvenienceVars2[@{fixed_section_ids}@.scriptVar]
@{FIXED_SECTION_SOURCE_Ys}@*******.ConvenienceVars2[@{fixed_section_ids}@.scriptVar]
@{FIXED_SECTION_ANGLEs}@*******.ConvenienceVars2[@{fixed_section_ids}@.scriptVar]
@{FIXED_SECTION_LENGTHs}@*******.ConvenienceVars2[@{fixed_section_ids}@.scriptVar]
@{FIXED_SECTION_CONNECTORS}@*******.ConvenienceVars2[@{FIXED_SECTION_CONNECTORS}@.printHeap.keyListFromMap]

-- Helper variables for fixed sections and connectors
@{
   -- @{fixed_section_ids}@******.scriptVar.contains[[sec]].setScriptVar[is_section_[sec]_fixed]
}@*******.for[[sec], 0, @{SECTIONS - 1}@.eval]

@{
@{
	@{
		@{ 
			@( (@{fixed_section_connector_[sec]}@.scriptVar.size > [con]) )@
			@( 0 )@
		}@*.if[@{fixed_section_connector_[sec]}@.isScriptVarDeclared].setScriptVar[temp, force].nil
-- @{
			@{fixed_section_connector_[sec]}@.isScriptVarDeclared && @{temp}@*.scriptVar
}@.eval[0].setScriptVar[is_connection_[con]_from_section_[sec]_fixed]
	}@**.for[[con], 0, @{MAXOUTGOINGCONNECTIONS - 1}@.eval]
}@***.for[[sec], 0, @{SECTIONS - 1}@.eval]
}@.removeBlankLines

@{FIXED_SECTION_CONNECTORS}@*******.printHeap.storeMapFromSequence[fixed_section_connectors_plain]
@{fixed_section_connectors_plain}@*******.writeConnectorsMap[@{MAXOUTGOINGCONNECTIONS}@.eval[0], @{SECTIONS}@.eval[0]]

-- EO Helper variables for fixed sections and connectors

-- Helper variables for the sections the non-egos may occupy: nonego_may_use_sec_[car]_[section] is 1 unless NONEGO_ALLOWED_SECTIONS lists the car without that section.
@{NONEGO_ALLOWED_SECTIONS}@*******.ConvenienceVars2[@{NONEGO_ALLOWED_SECTIONS}@.printHeap.keyListFromMap]

@{
@{
   @{
      @(@{nonego_allowed_section_[i]}@.scriptVar.contains[[sec]])@
      @(1)@
   }@*.if[@{nonego_allowed_section_[i]}@.isScriptVarDeclared].setScriptVar[nonego_may_use_sec_[i]_[sec], force].nil
}@**.for[[sec], 0, @{SECTIONS - 1}@.eval]
}@***.for[[i], 0, @{NONEGOS - 1}@.eval]

-- EO Helper variables for the sections the non-egos may occupy

-- Obstacles helper variables
@{RECT_OBSTACLES_TL_Xs}@*******.ConvenienceVars
@{RECT_OBSTACLES_TL_Ys}@*******.ConvenienceVars
@{RECT_OBSTACLES_BR_Xs}@*******.ConvenienceVars
@{RECT_OBSTACLES_BR_Ys}@*******.ConvenienceVars
@{RECT_OBSTACLES_SHIFT_MIN_Xs}@*******.ConvenienceVars
@{RECT_OBSTACLES_SHIFT_MAX_Xs}@*******.ConvenienceVars
@{RECT_OBSTACLES_SHIFT_MIN_Ys}@*******.ConvenienceVars
@{RECT_OBSTACLES_SHIFT_MAX_Ys}@*******.ConvenienceVars
@{RECT_OBSTACLES_GROW_MIN_Ws}@*******.ConvenienceVars
@{RECT_OBSTACLES_GROW_MAX_Ws}@*******.ConvenienceVars
@{RECT_OBSTACLES_GROW_MIN_Hs}@*******.ConvenienceVars
@{RECT_OBSTACLES_GROW_MAX_Hs}@*******.ConvenienceVars
@{WORKSPACE_BOUNDs}@*******.ConvenienceVars
-- obs_[obs]_[f]: the free-range obstacle bound, 0 where the list is shorter.
@{
   @{
      @{
         @(-- @{@{rect_obstacles_[f]_[obs]}@.scriptVar}@.setScriptVar[obs_[obs]_[f]])@
         @(-- @{0}@.setScriptVar[obs_[obs]_[f]])@
      }@*.if[@{@{rect_obstacles_[f]s_size}@.scriptVar > [obs]}@.eval]
   }@**.for[[f], @(shift_min_x)@@(shift_max_x)@@(shift_min_y)@@(shift_max_y)@@(grow_min_w)@@(grow_max_w)@@(grow_min_h)@@(grow_max_h)@]
}@***.for[[obs], 0, @{@{rect_obstacles_tl_xs_size}@.scriptVar - 1}@.eval]
@{
	-- @{@{@{obs_[obs]_shift_min_x}@.scriptVar || @{obs_[obs]_shift_max_x}@.scriptVar || @{obs_[obs]_shift_min_y}@.scriptVar || @{obs_[obs]_shift_max_y}@.scriptVar || @{obs_[obs]_grow_min_w}@.scriptVar || @{obs_[obs]_grow_max_w}@.scriptVar || @{obs_[obs]_grow_min_h}@.scriptVar || @{obs_[obs]_grow_max_h}@.scriptVar}@.eval[0]}@.setScriptVar[has_obstacle_[obs]_transform]
}@*.for[[obs], 0, @{@{rect_obstacles_tl_xs_size}@.scriptVar - 1}@.eval]
-- EO Obstacles helper variables

@{
@{@{#Fixed section ID [sec] is too high.}@.errorPrint}@*.if[@{[sec] >= SECTIONS}@****.eval]
}@*****.for[[sec], @{fixed_section_ids}@.scriptVar]

@{
	@(@{Section 0 needs to be fixed at 0/0/0, but is currently not fixed at all in FIXED_SECTION_IDs.}@.errorPrint)@
	@(@{@{Section 0 needs to be fixed at 0/0/0, but is currently fixed to some other position.}@****.errorPrint}@*****.if[@{ @{fixed_section_source_x_0}@.scriptVar || @{fixed_section_source_y_0}@.scriptVar || @{fixed_section_angle_0}@.scriptVar }@.eval])@
}@*****.if[@{ !@{is_section_0_fixed}@.scriptVar }@.eval]

-- ## EO Limiting degrees of freedom at COMPILE TIME for better performance ##

@{SIMPLE_LC}@*******.defaultValue[false]               -- Allow non-egos to switch a "half-lane" if time_since_last_lc has passed (true); otherwise full version by Christian H.

-- Below: Extend the simple LC by allowing more fine-granular steps between the lanes.
-- We do not keep this in synch with the full Christian implementation for now. I.e., use the default parameters to activate this.
@{LATERAL_LC_GRANULARITY}@*******.defaultValue[0]        -- 0 is how it was before, n > 0 increases technical number of lanes by n. Deliberately separating this from scaling (could discuss in future)
@{LANE_WIDTH}@*******.defaultValue[375]                  -- In cm. Default value 400 from highway-env (highway_env/road/lane.py).          Note that we have 375 in vfm...   (include/geometry/images.h)
@{VEHICLE_WIDTH}@*******.defaultValue[185]               -- In cm. Default value 200 from highway-env (highway_env/vehicle/kinematics.py). Note that we have 185.2 in vfm... (include/geometry/images.h)
@{VEHICLE_LENGTH}@*******.defaultValue[5]                -- In m(!). Default value 5.0 from highway-env (highway_env/vehicle/kinematics.py). Note that we have 4.923 in vfm... (include/geometry/images.h)
@{MAX_JUMP_OVER_TECHNICAL_LANES}@*******.defaultValue[1] -- For SIMPLE_LC, how big a step can be in one cycle by changing from one lane to another.
@{MAX_JUMP_UNTIL_VELOCITY}@*******.defaultValue[4]       -- For low speeds jump up to MAX_JUMP_OVER_TECHNICAL_LANES lanes.
@{MIN_JUMP_FROM_VELOCITY}@*******.defaultValue[25]       -- For high speeds jump only 1 lane. In between, linearly interpolated.


-- Parameters for "skipping" of CEXs.
@{DOUBLEMERGEPROTECTION}@*******.defaultValue[false] -- Prohibits non-ego LCs when in danger of a double-merge
@{BRAKEINHIBITION}@*******.defaultValue[false]       -- Prohibits non-egos in the front gaps to brake so hard that ego could not react on it in one step.
@{HARDBRAKEPREVENTION}@*******.defaultValue[-8]     -- Cuts out traces with very hard decelerations. Set to MINACCELEGO to deactivate.
@{FARMERGINGCARS}@*******.defaultValue[false]
@{ABORTREVOKE}@*******.defaultValue[false]
@{KEEP_EGO_FROM_GREEN}@*******.defaultValue[true]   -- Makes sure, ego never leaves the lanes.

-- Special purpose parameters.
@{FEASIBILITY}@*******.defaultValue[true] -- Includes defines needed for the ACA4.1 Fesibility study.
@{MAXSECPARTS}@*******.defaultValue[3] -- TODO: Number of segments a section is split into for the abstract model. Should be replaced by scaling (if possible).

-- EO Do not change.



@{@NUM_TECHNICAL_LANES = NUMLANES + LATERAL_LC_GRANULARITY}@*******.eval.nil

@{
@{
#error UCD_COMPACT_ENCODING requires ego-less UCD with simple lane changes and positive integer lane and jump counts
}@*.if[@{!(UCD && EGOLESS
	&& !REACHABILITY_ONLY
	&& SIMPLE_LC && NUM_TECHNICAL_LANES >= 1 && NUM_TECHNICAL_LANES == trunc(NUM_TECHNICAL_LANES)
	&& MAX_JUMP_OVER_TECHNICAL_LANES >= 1 && MAX_JUMP_OVER_TECHNICAL_LANES == trunc(MAX_JUMP_OVER_TECHNICAL_LANES))}@.eval]
}@***.if[@{UCD_COMPACT_ENCODING}@.eval]
