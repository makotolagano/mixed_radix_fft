library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Self-checking testbench for the show-ahead FIFOs of the IP: fifo_fwft
-- (block RAM FIFOs) and fifo_lut (distributed FIFOs), selected by G_IMPL:
--   "fwft"      fifo_fwft, capacity G_DEPTH + 3, valid gap up to 2 cycles
--   "lut"       fifo_lut with head register, capacity G_DEPTH + 1, no gap
--   "lut_async" fifo_lut without head register, capacity G_DEPTH, no gap
-- A reference queue in the testbench follows every write and
-- pop. Random writes (only while o_full = 0, like a credit-controlled writer)
-- and random pops run for many cycles with different duty cycles, so the
-- head/mid/rd_q bypass paths and the memory path are all used.
--
-- Checks on every cycle:
--   * o_rd_valid = 1 only when the reference queue is not empty. In fifo_fwft
--     a stored word can be invisible for at most 2 cycles (a word that goes
--     through the memory needs a memory read and rd_q before the head). In
--     fifo_lut a stored word is always visible
--   * no word is lost, duplicated or reordered
--   * o_rd_data = the oldest word of the reference queue when valid
--   * o_full = 1 only when G_DEPTH words are in the memory part, and the
--     total occupancy never exceeds the capacity of the implementation
entity tb_fifo_fwft is
	generic (
		G_IMPL   : string  := "fwft";
		G_DEPTH  : integer := 5;
		G_CYCLES : integer := 20000
	);
end entity tb_fifo_fwft;

architecture sim of tb_fifo_fwft is
	constant C_DW     : integer := 16;
	constant C_PERIOD : time    := 10 ns;
	constant C_QMAX   : integer := G_DEPTH + 8;

	function f_capacity return integer is
	begin
		if G_IMPL = "lut" then
			return G_DEPTH + 1;
		elsif G_IMPL = "lut_async" then
			return G_DEPTH;
		end if;
		return G_DEPTH + 3;
	end function;

	function f_max_gap return integer is
	begin
		if G_IMPL = "fwft" then
			return 2;
		end if;
		return 0;
	end function;

	constant C_CAPACITY : integer := f_capacity;
	constant C_MAX_GAP  : integer := f_max_gap;

	signal clk      : std_logic := '0';
	signal reset    : std_logic := '1';
	signal wr_en    : std_logic := '0';
	signal wr_data  : std_logic_vector(C_DW - 1 downto 0) := (others => '0');
	signal rd_en    : std_logic := '0';
	signal rd_data  : std_logic_vector(C_DW - 1 downto 0);
	signal rd_valid : std_logic;
	signal full     : std_logic;
	signal done     : boolean := false;

	function lcg(r : integer) return integer is
	begin
		return (r * 75 + 74) mod 65537;
	end function;
begin

	GEN_FWFT: if G_IMPL = "fwft" generate
		dut : entity work.fifo_fwft
			generic map (G_DATA_WIDTH => C_DW, G_DEPTH => G_DEPTH)
			port map (
				i_clk => clk, i_reset => reset,
				i_wr_en => wr_en, i_wr_data => wr_data,
				i_rd_en => rd_en, o_rd_data => rd_data, o_rd_valid => rd_valid,
				o_full => full);
	end generate GEN_FWFT;

	GEN_LUT: if G_IMPL /= "fwft" generate
		dut : entity work.fifo_lut
			generic map (G_DATA_WIDTH => C_DW, G_DEPTH => G_DEPTH,
			             G_OUT_REG => G_IMPL = "lut")
			port map (
				i_clk => clk, i_reset => reset,
				i_wr_en => wr_en, i_wr_data => wr_data,
				i_rd_en => rd_en, o_rd_data => rd_data, o_rd_valid => rd_valid,
				o_full => full);
	end generate GEN_LUT;

	clk <= not clk after C_PERIOD / 2 when not done else '0';

	check : process
		type t_q is array (0 to C_QMAX - 1) of integer;
		variable q            : t_q;
		variable q_head, q_n  : integer := 0;
		variable next_val     : integer := 1;
		variable rnd_w, rnd_r : integer := 12345;
		variable w, r         : boolean;
		variable wr_thr       : integer;
		variable rd_thr       : integer;
		variable errs         : integer := 0;
		variable pops         : integer := 0;
		variable max_n        : integer := 0;
		variable bubble       : integer := 0;   -- cycles with words stored but not valid
		variable max_bubble   : integer := 0;
	begin
		for i in 0 to 3 loop
			wait until rising_edge(clk);
		end loop;
		reset <= '0';

		for cyc in 0 to G_CYCLES - 1 loop
			-- let the edge settle, so o_full is the value for this cycle
			wait for 1 ns;
			-- change the write/read duty cycle every 2000 cycles:
			-- fill-heavy, drain-heavy, balanced, full rate both sides
			case (cyc / 2000) mod 4 is
				when 0      => wr_thr := 3; rd_thr := 1;
				when 1      => wr_thr := 1; rd_thr := 3;
				when 2      => wr_thr := 2; rd_thr := 2;
				when others => wr_thr := 4; rd_thr := 4;
			end case;
			rnd_w := lcg(rnd_w);
			rnd_r := lcg(rnd_r + 7);
			w := (rnd_w mod 4) < wr_thr and full = '0';
			r := (rnd_r mod 4) < rd_thr;

			wr_en   <= '1' when w else '0';
			wr_data <= std_logic_vector(to_unsigned(next_val mod 2**C_DW, C_DW));
			rd_en   <= '1' when r else '0';

			wait until falling_edge(clk);
			-- compare the presented head with the reference before the edge
			if rd_valid = '1' then
				if q_n = 0 then
					errs := errs + 1;
					report "valid with an empty reference queue" severity error;
				elsif to_integer(unsigned(rd_data)) /= q(q_head) mod 2**C_DW then
					errs := errs + 1;
					report "data mismatch: got " & integer'image(to_integer(unsigned(rd_data))) &
					       " exp " & integer'image(q(q_head)) severity error;
				end if;
			end if;
			if rd_valid = '0' and q_n > 0 then
				bubble := bubble + 1;
				if bubble > max_bubble then
					max_bubble := bubble;
				end if;
				if bubble > C_MAX_GAP then
					errs := errs + 1;
					report "stored word not visible after " & integer'image(bubble) &
					       " cycles" severity error;
				end if;
			else
				bubble := 0;
			end if;
			if full = '1' and q_n < G_DEPTH then
				errs := errs + 1;
				report "full with only " & integer'image(q_n) & " words" severity error;
			end if;

			wait until rising_edge(clk);
			-- update the reference with what the DUT took at this edge
			if r and rd_valid = '1' then
				q_head := (q_head + 1) mod C_QMAX;
				q_n    := q_n - 1;
				pops   := pops + 1;
			end if;
			if w then
				q((q_head + q_n) mod C_QMAX) := next_val;
				q_n      := q_n + 1;
				next_val := next_val + 1;
			end if;
			if q_n > max_n then
				max_n := q_n;
			end if;
			assert q_n <= C_CAPACITY
				report "occupancy above the FIFO capacity" severity error;
		end loop;

		wr_en <= '0';
		rd_en <= '0';
		if errs = 0 and pops > G_CYCLES / 4 and max_n >= G_DEPTH then
			report "TB PASS -- " & G_IMPL & " FIFO depth " & integer'image(G_DEPTH) & ": " &
			       integer'image(pops) & " pops checked, max occupancy " &
			       integer'image(max_n) & ", max valid gap " & integer'image(max_bubble) &
			       " cycles" severity note;
		else
			report "TB FAIL -- " & G_IMPL & " FIFO: " & integer'image(errs) & " errors, " &
			       integer'image(pops) & " pops, max occupancy " & integer'image(max_n)
				severity error;
		end if;
		done <= true;
		wait;
	end process check;

end architecture sim;
