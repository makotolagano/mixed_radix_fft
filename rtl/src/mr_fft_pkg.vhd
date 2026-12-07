library ieee;
use ieee.std_logic_1164.all;
use ieee.fixed_pkg.all;
use ieee.fixed_float_types.all;
use ieee.math_real.all;


-- Mixed radix FFT package
package mr_fft_pkg is

	-- data word stored in FIFOs and streamed between stages: s2.16.
	-- inside the preadder the datapath is wider, rounding happens only at the exits.
	constant c_fxp_int_width 		 	 : integer := 2;
	constant c_fxp_frac_width 		 : integer := 16;
	constant c_fxp_word_width 		 : integer := c_fxp_int_width + c_fxp_frac_width;
	constant c_guard_bits 				 : integer := 3;
	-- wide word for the preadder adder tree, exact for any s2.16 input
	constant c_fxp_int_wide_width  : integer := 5;
	constant c_fxp_frac_wide_width : integer := 18;
	-- product word, coefficient products trimmed to 22 fraction bits
	constant c_fxp_prod_int_width  : integer := 6;
	constant c_fxp_prod_frac_width : integer := 22;
	constant c_coeff_int_width 		 : integer := 2;
	constant c_coeff_frac_width 	 : integer := 16;
	constant c_twiddle_int_width   : integer := 2;
	constant c_twiddle_frac_width  : integer := 16;
	-- rounding mode of the datapath, must match the Python model
	constant c_fxp_round : fixed_round_style_type := fixed_round;

	-- a stage's supported FFT configs: (radix, stage_FFT_size_N) per config
	type t_config is record
			radix : natural; -- 2, 3 or 5
			size  : natural; -- twiddle size N at this stage for this config
	end record;
	type t_config_arr is array (natural range <>) of t_config;

	type t_nat_arr is array (natural range <>) of natural;

	-- supported FFT lengths: N = base * 2^i * 3^j * 5^k <= max.
	-- everything else (configs, slots, tables) is derived from these two.
	constant c_fft_size_base : natural := 12;
	constant c_max_fft_size  : natural := 3300;

	-- radix-2^2 pairs on slots (0,1), (2,3), (4,5): the first stage of a pair
	-- only multiplies by -j (no ROM, no rotator), its W factor moves into the
	-- twiddle of the second stage. must match DEFAULT_R22 in model/mr_fft_ip.py.
	constant c_use_r22 : boolean := true;
	-- balanced scaling schedule (radix-3 shifts 1 or 2, radix-5 shifts 2 or 3,
	-- cumulative gain <= 1) instead of the fixed 1/2/3. must match
	-- DEFAULT_SCALING in model/mr_fft_ip.py.
	constant c_balanced_scaling : boolean := true;

	-- number of supported FFT lengths
	function f_num_configs return natural;
	-- supported FFT lengths, ascending; index = config index (i_config_sel)
	function f_fft_sizes return t_nat_arr;
	-- final scaler constants, one per FFT size: round(2**frac * 2**total_shift / N).
	-- s4.21 fits the 25-bit DSP A port, the data word takes the 18-bit B port.
	constant c_scale_int  : natural := 4;
	constant c_scale_frac : natural := 21;
	function f_fft_scales return t_nat_arr;
	-- slot counts: radix235 = max #5s, radix23 = max(#3s + #5s) - radix235, radix2 = the rest
	function f_num_r2_slots   return natural;
	function f_num_r23_slots  return natural;
	function f_num_r235_slots return natural;
	function f_num_slots      return natural;
	-- capability of a slot: 0 radix2, 1 radix23, 2 radix235. radix2 slots come first.
	function f_slot_capability(slot : natural) return natural;
	function f_ram_style(depth : natural) return string;
	-- (radix, size) of every config at a slot, bypassed configs get (1, 1)
	function f_slot_configs(slot : natural) return t_config_arr;
	-- exit shift of every config at a slot (0 for bypass)
	function f_slot_shifts(slot : natural) return t_nat_arr;
	-- static rotation mode of a slot: 0 normal, 1 trivial (first stage of a
	-- radix-2^2 pair: multiply by -j only, no ROM, no rotator)
	function f_slot_rot_mode(slot : natural) return natural;
	-- per config at a slot: 1 when the slot is the second stage of a radix-2^2
	-- pair (deferred twiddle from the table of size 2N), else 0
	function f_slot_tw_defer(slot : natural) return t_nat_arr;

	type t_cmplx is record
		re : sfixed(c_fxp_int_width-1 downto -c_fxp_frac_width);
		im : sfixed(c_fxp_int_width-1 downto -c_fxp_frac_width);
  end record t_cmplx;
 
	type t_cmplx_wide is record
		re : sfixed(c_fxp_int_wide_width-1 downto -c_fxp_frac_wide_width);
		im : sfixed(c_fxp_int_wide_width-1 downto -c_fxp_frac_wide_width);
  end record t_cmplx_wide;

	type t_cmplx_coeff is record
		re : sfixed(c_coeff_int_width-1 downto -c_coeff_frac_width);
		im : sfixed(c_coeff_int_width-1 downto -c_coeff_frac_width);
	end record t_cmplx_coeff;

	type t_cmplx_prod is record
		re : sfixed(c_fxp_prod_int_width-1 downto -c_fxp_prod_frac_width);
		im : sfixed(c_fxp_prod_int_width-1 downto -c_fxp_prod_frac_width);
	end record t_cmplx_prod;

	type t_cmplx_mult is record
		re : sfixed(c_fxp_int_width+c_twiddle_int_width+1-1 downto -(c_fxp_frac_width+c_twiddle_frac_width));
		im : sfixed(c_fxp_int_width+c_twiddle_int_width+1-1 downto -(c_fxp_frac_width+c_twiddle_frac_width));
  end record t_cmplx_mult;

  type t_cmplx_wide_mult is record
		re : sfixed(c_fxp_int_wide_width+c_coeff_int_width+1-1 downto -(c_fxp_frac_wide_width+c_coeff_frac_width));
		im : sfixed(c_fxp_int_wide_width+c_coeff_int_width+1-1 downto -(c_fxp_frac_wide_width+c_coeff_frac_width));
  end record t_cmplx_wide_mult;

  type t_cmplx_twiddle is record
		re : sfixed(c_twiddle_int_width-1 downto -c_twiddle_frac_width);
		im : sfixed(c_twiddle_int_width-1 downto -c_twiddle_frac_width);
  end record t_cmplx_twiddle;

	-- helper functions and operators
	function clogb2(n : integer) return integer;
	function get_max_radix(capability : natural) return natural;
	function get_delay_cnt(configs : t_config_arr) return natural;
	function get_max_size(configs : t_config_arr) return natural;
	-- preadder pipeline depth, 0 when not pipelined
	function preadder_latency(capability : natural; pipelined : boolean) return natural;
	-- rotator pipeline depth, 0 when combinational
	function rotator_latency(pipelined : boolean) return natural;
	function "+" (left, right : t_cmplx_wide) return t_cmplx_wide;
	function "-" (left, right : t_cmplx_wide) return t_cmplx_wide;
	function "*" (left : t_cmplx_wide; right : t_cmplx_coeff) return t_cmplx_wide;
	function "*" (left : t_cmplx; right : t_cmplx_twiddle) return t_cmplx;
	function resize(arg : t_cmplx; size_res : t_cmplx_wide) return t_cmplx_wide;
	function resize(arg : t_cmplx_wide; size_res : t_cmplx) return t_cmplx;
	function shift_right(arg : t_cmplx_wide; shift_amount : integer) return t_cmplx_wide;

	constant c_k2_re : sfixed(c_coeff_int_width-1 downto -c_coeff_frac_width):=
		to_sfixed(0.5 * (COS(MATH_2_PI / 5.0) - COS(2.0 * MATH_2_PI / 5.0)), c_coeff_int_width-1, -c_coeff_frac_width, fixed_wrap, c_fxp_round);

	constant c_k2 : t_cmplx_coeff := (
		re => c_k2_re,
		im => (others => '0')
	);

	constant c_k3_im : sfixed(c_coeff_int_width-1 downto -c_coeff_frac_width) :=
		to_sfixed(SIN(2.0 * MATH_2_PI / 5.0) - SIN(MATH_2_PI / 5.0), c_coeff_int_width-1, -c_coeff_frac_width, fixed_wrap, c_fxp_round);

	constant c_k3 : t_cmplx_coeff := (
		re => (others => '0'),
		im => c_k3_im
	);

	constant c_k4_im : sfixed(c_coeff_int_width-1 downto -c_coeff_frac_width) :=
		to_sfixed(-SIN(2.0 * MATH_2_PI / 5.0), c_coeff_int_width-1, -c_coeff_frac_width, fixed_wrap, c_fxp_round);

	constant c_k4 : t_cmplx_coeff := (
		re => (others => '0'),
		im => c_k4_im
	);

	constant c_k5_im : sfixed(c_coeff_int_width-1 downto -c_coeff_frac_width) :=
		to_sfixed(SIN(2.0 * MATH_2_PI / 5.0) + SIN(MATH_2_PI / 5.0), c_coeff_int_width-1, -c_coeff_frac_width, fixed_wrap, c_fxp_round);

	constant c_k5 : t_cmplx_coeff := (
		re => (others => '0'),
		im => c_k5_im
	);

	constant c_k6_re : sfixed(c_coeff_int_width-1 downto -c_coeff_frac_width) :=
		to_sfixed(-SQRT(3.0) / 2.0, c_coeff_int_width-1, -c_coeff_frac_width, fixed_wrap, c_fxp_round);

	constant c_k6 : t_cmplx_coeff := (
		re => c_k6_re,
		im => (others => '0')
	);


end package mr_fft_pkg;
 
package body mr_fft_pkg is

	-- ceil(log2(n)), minimum of 1 bit.
	function clogb2(n : integer) return integer is
		variable res : integer := 0;
		variable v   : integer := n - 1;
	begin
		while v > 0 loop
			res := res + 1;
			v   := v / 2;
		end loop;
		if res = 0 then
			res := 1;
		end if;
		return res;
	end function;

  function get_max_radix(capability : natural) return natural is
  begin
    if capability = 2 then
      return 5;
		elsif capability = 1 then
      return 3;
    elsif capability = 0 then
      return 2;
    else
      return 0;
    end if;
  end function get_max_radix;

	function get_delay_cnt(configs : t_config_arr) return natural is
		variable max_N : natural := 0;
		variable radix : natural := 0;
	begin
		for i in configs'range loop
			if configs(i).size > max_N then
				max_N := configs(i).size;
				radix := configs(i).radix;
			end if;
		end loop;
		return (max_N/radix);
	end function get_delay_cnt;

	function get_max_size(configs : t_config_arr) return natural is
		variable m : natural := 1;
	begin
		for i in configs'range loop
			if configs(i).size > m then
				m := configs(i).size;
			end if;
		end loop;
		return m;
	end function get_max_size;

	function preadder_latency(capability : natural; pipelined : boolean) return natural is
	begin
		if not pipelined then
			return 0;
		end if;
		case capability is
			when 2      => return 3;  -- radix235: t1 adds / raw products / round + t3 adds
			when 1      => return 3;  -- radix23:  t0 adds / raw k6 product / round + t2 adds
			when others => return 1;  -- radix2:   registered butterfly outputs
		end case;
	end function preadder_latency;

	function rotator_latency(pipelined : boolean) return natural is
	begin
		if pipelined then
			return 5;  -- operand regs x2, M regs, post-adder/P regs, rounding reg
		else
			return 0;
		end if;
	end function rotator_latency;

	-- number of factors p in n
	function f_count_factor(n : natural; p : natural) return natural is
		variable v : natural := n;
		variable c : natural := 0;
	begin
		while v mod p = 0 loop
			v := v / p;
			c := c + 1;
		end loop;
		return c;
	end function f_count_factor;

	function f_num_configs return natural is
		variable n2, n3, n5 : natural;
		variable cnt        : natural := 0;
	begin
		n2 := c_fft_size_base;
		while n2 <= c_max_fft_size loop
			n3 := n2;
			while n3 <= c_max_fft_size loop
				n5 := n3;
				while n5 <= c_max_fft_size loop
					cnt := cnt + 1;
					n5  := n5 * 5;
				end loop;
				n3 := n3 * 3;
			end loop;
			n2 := n2 * 2;
		end loop;
		return cnt;
	end function f_num_configs;

	function f_fft_sizes return t_nat_arr is
		variable sizes      : t_nat_arr(0 to f_num_configs - 1);
		variable idx        : natural := 0;
		variable n2, n3, n5 : natural;
		variable tmp        : natural;
		variable j          : natural;
	begin
		n2 := c_fft_size_base;
		while n2 <= c_max_fft_size loop
			n3 := n2;
			while n3 <= c_max_fft_size loop
				n5 := n3;
				while n5 <= c_max_fft_size loop
					sizes(idx) := n5;
					idx        := idx + 1;
					n5         := n5 * 5;
				end loop;
				n3 := n3 * 3;
			end loop;
			n2 := n2 * 2;
		end loop;
		-- sort ascending, config index = rank of N
		for i in 1 to sizes'high loop
			tmp := sizes(i);
			j   := i;
			while j > 0 loop
				exit when sizes(j - 1) <= tmp;
				sizes(j) := sizes(j - 1);
				j        := j - 1;
			end loop;
			sizes(j) := tmp;
		end loop;
		return sizes;
	end function f_fft_sizes;

	-- radix per slot for size n (1 = bypass): 2s first, then 3s from the first
	-- radix23 slot, then 5s from the first radix235 slot. with c_use_r22 an odd
	-- number of 2s below 6 puts the single 2 on the second slot of the next
	-- pair, so every active pair-first slot (0, 2, 4) is followed by a 2.
	-- slot counts are fixed here (5, 3, 3): the r22 rule needs them.
	function f_placement(n : natural) return t_nat_arr is
		constant c_slots    : natural := 11;
		constant first_r23  : natural := 5;
		constant first_r235 : natural := 8;
		variable ra  : t_nat_arr(0 to c_slots - 1) := (others => 1);
		variable a   : natural := f_count_factor(n, 2);
		variable pos : natural := 0;
	begin
		for r in 1 to a loop
			if c_use_r22 and a < 6 and a mod 2 = 1 and r = a then
				pos := pos + 1;   -- skip the first slot of the last pair
			end if;
			ra(pos) := 2;
			pos     := pos + 1;
		end loop;
		if pos < first_r23 then
			pos := first_r23;
		end if;
		for r in 1 to f_count_factor(n, 3) loop
			ra(pos) := 3;
			pos     := pos + 1;
		end loop;
		if pos < first_r235 then
			pos := first_r235;
		end if;
		for r in 1 to f_count_factor(n, 5) loop
			ra(pos) := 5;
			pos     := pos + 1;
		end loop;
		return ra;
	end function f_placement;

	-- exit shift per slot for size n (0 = bypass), along the active radices in
	-- chain order. balanced: smallest candidate shift that keeps the
	-- cumulative gain prod(r) / prod(2^s) <= 1 (integer rule, same as
	-- shift_schedule in model/mr_fft_ip.py)
	function f_shift_placement(n : natural) return t_nat_arr is
		constant ra     : t_nat_arr := f_placement(n);
		variable sh     : t_nat_arr(ra'range) := (others => 0);
		variable prod_r : natural := 1;
		variable prod_s : natural := 1;
		variable s      : natural;
	begin
		for i in ra'range loop
			if ra(i) > 1 then
				case ra(i) is
					when 2      => s := 1;
					when 3      => s := 2;
					when others => s := 3;
				end case;
				if c_balanced_scaling and ra(i) /= 2 then
					-- try the smaller candidate (radix-3: 1, radix-5: 2)
					if prod_r * ra(i) <= prod_s * 2 ** (s - 1) then
						s := s - 1;
					end if;
				end if;
				prod_r := prod_r * ra(i);
				prod_s := prod_s * 2 ** s;
				sh(i)  := s;
			end if;
		end loop;
		return sh;
	end function f_shift_placement;

	function f_total_shift(n : natural) return natural is
		constant sh : t_nat_arr := f_shift_placement(n);
		variable t  : natural := 0;
	begin
		for i in sh'range loop
			t := t + sh(i);
		end loop;
		return t;
	end function f_total_shift;

	function f_fft_scales return t_nat_arr is
		constant sizes : t_nat_arr := f_fft_sizes;
		variable t     : t_nat_arr(sizes'range);
		variable sh    : natural;
	begin
		for i in sizes'range loop
			-- total exit shift of the scaling schedule (fixed or balanced)
			sh := f_total_shift(sizes(i));
			t(i) := natural(round(2.0 ** c_scale_frac * 2.0 ** sh / real(sizes(i))));
		end loop;
		return t;
	end function f_fft_scales;

	function f_num_r235_slots return natural is
		constant sizes : t_nat_arr := f_fft_sizes;
		variable m     : natural   := 0;
	begin
		for i in sizes'range loop
			if f_count_factor(sizes(i), 5) > m then
				m := f_count_factor(sizes(i), 5);
			end if;
		end loop;
		return m;
	end function f_num_r235_slots;

	function f_num_r23_slots return natural is
		constant sizes : t_nat_arr := f_fft_sizes;
		variable f     : natural;
		variable m     : natural := 0;
	begin
		for i in sizes'range loop
			f := f_count_factor(sizes(i), 3) + f_count_factor(sizes(i), 5);
			if f > m then
				m := f;
			end if;
		end loop;
		return m - f_num_r235_slots;
	end function f_num_r23_slots;

	function f_num_r2_slots return natural is
		constant sizes : t_nat_arr := f_fft_sizes;
		variable f     : natural;
		variable m     : natural := 0;
	begin
		for i in sizes'range loop
			f := f_count_factor(sizes(i), 2) + f_count_factor(sizes(i), 3) + f_count_factor(sizes(i), 5);
			if f > m then
				m := f;
			end if;
		end loop;
		return m - f_num_r23_slots - f_num_r235_slots;
	end function f_num_r2_slots;

	function f_num_slots return natural is
	begin
		return f_num_r2_slots + f_num_r23_slots + f_num_r235_slots;
	end function f_num_slots;

	function f_slot_capability(slot : natural) return natural is
	begin
		if slot < f_num_r2_slots then
			return 0;
		elsif slot < f_num_r2_slots + f_num_r23_slots then
			return 1;
		else
			return 2;
		end if;
	end function f_slot_capability;

	function f_ram_style(depth : natural) return string is
	begin
		if depth >= 128 then
			return "block";
		else
			return "distributed";
		end if;
	end function f_ram_style;

	-- each config's radices [2..][3..][5..] go to the earliest slot that can take them,
	-- the rest of the slots are bypassed. size at a slot is the product of the radices
	-- from this slot to the end.
	function f_slot_configs(slot : natural) return t_config_arr is
		constant sizes      : t_nat_arr := f_fft_sizes;
		constant num_slots  : natural   := f_num_slots;
		variable radix_at   : t_nat_arr(0 to num_slots - 1);
		variable prod       : natural;
		variable cfgs       : t_config_arr(0 to sizes'length - 1);
	begin
		assert slot < num_slots
			report "f_slot_configs: slot " & integer'image(slot) & " out of range"
			severity failure;
		assert num_slots = 11 and f_num_r2_slots = 5 and f_num_r23_slots = 3
			report "f_slot_configs: f_placement assumes the 5/3/3 slot layout"
			severity failure;
		for c in sizes'range loop
			radix_at := f_placement(sizes(c));
			-- capability check: 3s only in radix23/radix235 slots, 5s only in radix235
			for s in radix_at'range loop
				assert radix_at(s) <= get_max_radix(f_slot_capability(s))
					report "f_slot_configs: radix too large for slot " & integer'image(s) &
					       ", N=" & integer'image(sizes(c))
					severity failure;
			end loop;
			-- radix-2^2: an active pair-first slot must be followed by a radix-2 slot
			if c_use_r22 then
				for s in 0 to 2 loop
					assert radix_at(2 * s) = 1 or (radix_at(2 * s) = 2 and radix_at(2 * s + 1) = 2)
						report "f_slot_configs: radix-2^2 pair rule broken, N=" & integer'image(sizes(c))
						severity failure;
				end loop;
			end if;
			-- sub-FFT length at this slot
			prod := 1;
			for s in num_slots - 1 downto slot loop
				prod := prod * radix_at(s);
			end loop;
			if radix_at(slot) = 1 then
				cfgs(c) := (radix => 1, size => 1);
			else
				cfgs(c) := (radix => radix_at(slot), size => prod);
			end if;
			-- self-check: the placed radices must multiply back to N
			for s in slot - 1 downto 0 loop
				prod := prod * radix_at(s);
			end loop;
			assert prod = sizes(c)
				report "f_slot_configs: placement does not decompose N=" & integer'image(sizes(c))
				severity failure;
		end loop;
		return cfgs;
	end function f_slot_configs;

	function f_slot_shifts(slot : natural) return t_nat_arr is
		constant sizes : t_nat_arr := f_fft_sizes;
		variable sh    : t_nat_arr(0 to sizes'length - 1);
		variable all_s : t_nat_arr(0 to f_num_slots - 1);
	begin
		for c in sizes'range loop
			all_s := f_shift_placement(sizes(c));
			sh(c) := all_s(slot);
		end loop;
		return sh;
	end function f_slot_shifts;

	function f_slot_rot_mode(slot : natural) return natural is
	begin
		if c_use_r22 and slot < 6 and slot mod 2 = 0 then
			return 1;
		end if;
		return 0;
	end function f_slot_rot_mode;

	function f_slot_tw_defer(slot : natural) return t_nat_arr is
		constant sizes : t_nat_arr := f_fft_sizes;
		variable d     : t_nat_arr(0 to sizes'length - 1) := (others => 0);
		variable ra    : t_nat_arr(0 to f_num_slots - 1);
	begin
		if c_use_r22 and slot < 6 and slot mod 2 = 1 then
			for c in sizes'range loop
				ra := f_placement(sizes(c));
				if ra(slot - 1) > 1 then
					d(c) := 1;
				end if;
			end loop;
		end if;
		return d;
	end function f_slot_tw_defer;

	function "+" (left, right : t_cmplx_wide) return t_cmplx_wide is
    variable result : t_cmplx_wide;
	begin
		result.re := resize(left.re + right.re, c_fxp_int_wide_width-1, -c_fxp_frac_wide_width, fixed_wrap, c_fxp_round);
		result.im := resize(left.im + right.im, c_fxp_int_wide_width-1, -c_fxp_frac_wide_width, fixed_wrap, c_fxp_round);
		return result;
	end function;

	function "-" (left, right : t_cmplx_wide) return t_cmplx_wide is
		variable result : t_cmplx_wide;
	begin
		result.re := resize(left.re - right.re, c_fxp_int_wide_width-1, -c_fxp_frac_wide_width, fixed_wrap, c_fxp_round);
		result.im := resize(left.im - right.im, c_fxp_int_wide_width-1, -c_fxp_frac_wide_width, fixed_wrap, c_fxp_round);
		return result;
	end function;

	function "*" (left : t_cmplx_wide; right : t_cmplx_coeff) return t_cmplx_wide is
		variable result 		 : t_cmplx_wide;
		variable mult_result : t_cmplx_wide_mult;
	begin
		mult_result.re := left.re * right.re - left.im * right.im;
		mult_result.im := left.re * right.im + left.im * right.re;
		result.re := resize(mult_result.re, result.re, fixed_wrap, c_fxp_round);
		result.im := resize(mult_result.im, result.im, fixed_wrap, c_fxp_round);
		return result;
	end function;

	-- rotator product: 4 multipliers, one half-up rounding at the exit
	function "*" (left : t_cmplx; right : t_cmplx_twiddle) return t_cmplx is
		variable result 		 : t_cmplx;
		variable mult_result : t_cmplx_mult;
		constant c_half : sfixed(0 downto -(c_fxp_frac_width + 1)) :=
			to_sfixed(2.0 ** (-(c_fxp_frac_width + 1)), 0, -(c_fxp_frac_width + 1));
	begin
		mult_result.re := left.re * right.re - left.im * right.im;
		mult_result.im := left.re * right.im + left.im * right.re;
		result.re := resize(mult_result.re + c_half, result.re, fixed_wrap, fixed_truncate);
		result.im := resize(mult_result.im + c_half, result.im, fixed_wrap, fixed_truncate);
		return result;
	end function;

	function resize(arg : t_cmplx; size_res : t_cmplx_wide) return t_cmplx_wide is
		variable result : t_cmplx_wide;
	begin
		result.re := resize(arg.re, result.re, fixed_wrap, c_fxp_round);
		result.im := resize(arg.im, result.im, fixed_wrap, c_fxp_round);
		return result;
	end function;

	function resize(arg : t_cmplx_wide; size_res : t_cmplx) return t_cmplx is
		variable result : t_cmplx;
	begin
		result.re := resize(arg.re, result.re, fixed_wrap, c_fxp_round);
		result.im := resize(arg.im, result.im, fixed_wrap, c_fxp_round);
		return result;
	end function;

	function shift_right(arg : t_cmplx_wide; shift_amount : integer) return t_cmplx_wide is
		variable result : t_cmplx_wide;
	begin
		result.re := resize(shift_right(arg.re, shift_amount), result.re, fixed_wrap, c_fxp_round);
		result.im := resize(shift_right(arg.im, shift_amount), result.im, fixed_wrap, c_fxp_round);
		return result;
	end function;
 
end package body mr_fft_pkg;