library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Custom packages
library work;
use work.mr_fft_pkg.all;

-- radix-1 and delay-1 come in as registered quasi-static values
-- (no local -1 registers). o_last and o_fill_oh are registered, computed from
-- the next phase, so the per-beat decode starts from flops.
entity mr_fft_phase_delay_gen is
	generic (
		G_CAPABILITY : natural := 2;
		G_DELAY_CNT : natural := 16;
		G_MAX_RADIX : natural := 4
	);
	port (
		i_clk : in  std_logic;
    i_reset : in  std_logic;

    i_radix_m1 : in  unsigned(clogb2(G_MAX_RADIX) - 1 downto 0);
		i_delay_m1 : in  unsigned(clogb2(G_DELAY_CNT) - 1 downto 0);
		i_en : in  std_logic;

    o_phase : out std_logic_vector(clogb2(G_MAX_RADIX) - 1 downto 0);
		o_delay_cnt : out std_logic_vector(clogb2(G_DELAY_CNT) - 1 downto 0);
		o_delay_last : out std_logic;   -- delay_cnt = delay-1 (combinational)
		o_last : out std_logic;         -- phase = radix-1 (registered)
		-- one-hot fill phase (phase = i and not last), registered
		o_fill_oh : out std_logic_vector(G_MAX_RADIX - 2 downto 0)
    );
end entity mr_fft_phase_delay_gen;

architecture rtl of mr_fft_phase_delay_gen is
	signal phase_cnt : unsigned(clogb2(G_MAX_RADIX) - 1 downto 0) := (others => '0');
	signal delay_cnt : unsigned(clogb2(G_DELAY_CNT) - 1 downto 0) := (others => '0');
	signal delay_wrap : std_logic;
	signal phase_d   : unsigned(clogb2(G_MAX_RADIX) - 1 downto 0);
	signal last_r    : std_logic := '0';
	signal fill_r    : std_logic_vector(G_MAX_RADIX - 2 downto 0) := (others => '0');
begin

	delay_wrap <= '1' when delay_cnt = i_delay_m1 else '0';

	-- next phase
	PROC_PHASE_D: process(all)
	begin
		phase_d <= phase_cnt;
		if i_en = '1' and delay_wrap = '1' then
			if phase_cnt = i_radix_m1 then
				phase_d <= (others => '0');
			else
				phase_d <= phase_cnt + 1;
			end if;
		end if;
	end process PROC_PHASE_D;

	PROC_PHASE_CNT: process(i_clk)
	begin
		if rising_edge(i_clk) then
			if (i_reset = '1') then
				phase_cnt <= (others => '0');
			else
				phase_cnt <= phase_d;
			end if;
			-- flags follow phase_d every cycle, so a radix change is picked up
			-- one cycle after i_radix_m1 changes (inside the settle window)
			if phase_d = i_radix_m1 then
				last_r <= '1';
			else
				last_r <= '0';
			end if;
			for i in fill_r'range loop
				if phase_d = i and phase_d /= i_radix_m1 then
					fill_r(i) <= '1';
				else
					fill_r(i) <= '0';
				end if;
			end loop;
		end if;
	end process PROC_PHASE_CNT;

	PROC_DELAY_CNT: process(i_clk)
	begin
		if rising_edge(i_clk) then
			if (i_reset = '1') then
				delay_cnt <= (others => '0');
			else
				if (i_en = '1') then
					delay_cnt <= delay_cnt + 1;
					if (delay_wrap = '1') then
						delay_cnt <= (others => '0');
					end if;
				end if;
			end if;
		end if;
	end process PROC_DELAY_CNT;

	o_phase <= std_logic_vector(phase_cnt);
	o_delay_cnt <= std_logic_vector(delay_cnt);
	o_delay_last <= delay_wrap;
	o_last <= last_r;
	o_fill_oh <= fill_r;

end architecture rtl;
