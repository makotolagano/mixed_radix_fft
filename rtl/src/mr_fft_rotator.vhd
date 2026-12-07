library ieee;
use ieee.std_logic_1164.all;
use ieee.fixed_pkg.all;
use ieee.fixed_float_types.all;

-- Custom packages
library work;
use work.mr_fft_pkg.all;

-- Rotator: o_sample = i_sample * i_twiddle, same result as the mr_fft_pkg "*"
-- operator (exact product, one half-up rounding at the exit).
--
-- G_PIPELINE = false: combinational "*" operator (4 multipliers).
-- G_PIPELINE = true : 3-multiplier (Gauss) form in 3 DSP48E1, 5 register
--   stages: input regs, K1 pre-adder, K1 product + K2/K3 pre-adders,
--   K1 P (with the rounding bias) + K2/K3 products, K2/K3 P. the output is a
--   bit select of P. no enables, the valid bit travels alongside.
entity mr_fft_rotator is
	generic (
		G_PIPELINE : boolean := true
	);
	port (
		i_clk 		: in  std_logic := '0';
		i_reset 	: in  std_logic := '0';

		i_valid 	: in  std_logic := '1';
		i_sample 	: in  t_cmplx;
		i_twiddle : in  t_cmplx_twiddle;

		o_valid 	: out std_logic;
		o_sample 	: out t_cmplx
	);
end entity mr_fft_rotator;

architecture rtl of mr_fft_rotator is

	-- one 18x18 product
	subtype t_prod is sfixed(c_fxp_int_width + c_twiddle_int_width - 1
	                         downto -(c_fxp_frac_width + c_twiddle_frac_width));
	-- product sum, one growth bit
	subtype t_prod_sum is sfixed(c_fxp_int_width + c_twiddle_int_width
	                             downto -(c_fxp_frac_width + c_twiddle_frac_width));
	-- half-up rounding constant, half LSB of the data word
	constant c_half : sfixed(0 downto -(c_fxp_frac_width + 1)) :=
		to_sfixed(2.0 ** (-(c_fxp_frac_width + 1)), 0, -(c_fxp_frac_width + 1));

begin

	GEN_COMB: if not G_PIPELINE generate
		o_sample <= i_sample * i_twiddle;
		o_valid  <= i_valid;
	end generate GEN_COMB;

	GEN_PIPE: if G_PIPELINE generate
		-- 3-multiplier (Gauss) form, exact before the single rounding:
		--   k1 = c (a + b) + half,  k2 = a (d - c),  k3 = b (c + d)
		--   re = k1 - k3 = ac - bd + half,  im = k1 + k2 = ad + bc + half
		-- DSP48E1 map: each sum is a pre-adder (AD reg), the other operand on B.
		-- K1: D=a A=b B=c C=half. K3: D=d A=c B=b, P = PCIN(k1) - M.
		-- K2: D=d A=c B=a, P = C(k1) + M. K2/K3 start one cycle later.
		subtype t_d is sfixed(c_fxp_int_width - 1 downto -c_fxp_frac_width);
		subtype t_t is sfixed(c_twiddle_int_width - 1 downto -c_twiddle_frac_width);
		subtype t_sum is sfixed(c_fxp_int_width downto -c_fxp_frac_width);        -- s3.16
		subtype t_tsum is sfixed(c_twiddle_int_width downto -c_twiddle_frac_width); -- s3.16
		subtype t_m is sfixed(c_fxp_int_width + c_twiddle_int_width
		                      downto -(c_fxp_frac_width + c_twiddle_frac_width));   -- s5.32
		subtype t_p1 is sfixed(c_fxp_int_width + c_twiddle_int_width + 1
		                       downto -(c_fxp_frac_width + c_twiddle_frac_width));  -- s6.32
		subtype t_p2 is sfixed(c_fxp_int_width + c_twiddle_int_width + 2
		                       downto -(c_fxp_frac_width + c_twiddle_frac_width));  -- s7.32
		-- s1: input registers (A/D/B1)
		signal a1, b1 : t_d;
		signal c1, d1 : t_t;
		-- s2: K1 pre-adder, delayed operands for K2/K3 (A2/B2, one fabric reg for d)
		signal ab2 : t_sum;
		signal a2, b2 : t_d;
		signal c2, d2 : t_t;
		-- s3: K1 product (M), K2/K3 pre-adders (AD), B2 for K2/K3
		signal k1m : t_m;
		signal dmc3, cpd3 : t_tsum;
		signal a3, b3 : t_d;
		-- s4: K1 P (with bias), K2/K3 products (M)
		signal k1p : t_p1;
		signal k2m, k3m : t_m;
		-- s5: K2/K3 P
		signal re_p, im_p : t_p2;
		signal v : std_logic_vector(1 to 5);
	begin
		PROC_PIPE: process(i_clk)
		begin
			if rising_edge(i_clk) then
				a1 <= i_sample.re;  b1 <= i_sample.im;
				c1 <= i_twiddle.re; d1 <= i_twiddle.im;

				ab2 <= a1 + b1;
				a2 <= a1; b2 <= b1; c2 <= c1; d2 <= d1;

				k1m  <= ab2 * c2;
				dmc3 <= d2 - c2;
				cpd3 <= c2 + d2;
				a3 <= a2; b3 <= b2;

				k1p <= resize(k1m + c_half, k1p, fixed_wrap, fixed_truncate);
				k2m <= resize(a3 * dmc3, k2m, fixed_wrap, fixed_truncate);
				k3m <= resize(b3 * cpd3, k3m, fixed_wrap, fixed_truncate);

				re_p <= resize(k1p - k3m, re_p, fixed_wrap, fixed_truncate);
				im_p <= resize(k1p + k2m, im_p, fixed_wrap, fixed_truncate);

				if i_reset = '1' then
					v <= (others => '0');
				else
					v <= i_valid & v(1 to 4);
				end if;
			end if;
		end process PROC_PIPE;

		-- the bias is already in k1, the exit is a plain bit select
		o_sample.re <= resize(re_p, o_sample.re, fixed_wrap, fixed_truncate);
		o_sample.im <= resize(im_p, o_sample.im, fixed_wrap, fixed_truncate);
		o_valid <= v(5);
	end generate GEN_PIPE;

end architecture rtl;
