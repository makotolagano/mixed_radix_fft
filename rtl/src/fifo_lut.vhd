library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Show-ahead FIFO for distributed RAM (used by mr_fft_fifo for every FIFO
-- whose RAM style is not "block").
-- LUTRAM has an asynchronous read port, so no read pipeline is needed:
--   G_OUT_REG = true : one head register, loaded from mem(rd_ptr) or, when
--                      the memory is empty, directly from i_wr_data.
--                      Capacity G_DEPTH + 1. o_rd_data is a flop.
--   G_OUT_REG = false: o_rd_data = mem(rd_ptr) (async read). Capacity G_DEPTH.
-- In both modes a word written into an empty FIFO is visible 1 cycle later
-- and o_rd_valid never drops while the FIFO holds a word.
-- o_full = memory holds G_DEPTH words. A write in the cycle of a pop is
-- accepted even when the memory is full.
entity fifo_lut is
	generic (
		G_DATA_WIDTH : integer := 36;
		G_DEPTH      : integer := 32;
		G_OUT_REG    : boolean := true
	);
	port (
		i_clk      : in  std_logic;
		i_reset    : in  std_logic;
		i_wr_en    : in  std_logic;
		i_wr_data  : in  std_logic_vector(G_DATA_WIDTH-1 downto 0);
		i_rd_en    : in  std_logic;
		o_rd_data  : out std_logic_vector(G_DATA_WIDTH-1 downto 0);
		o_rd_valid : out std_logic;
		o_full     : out std_logic
	);
end entity fifo_lut;

architecture rtl of fifo_lut is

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

	constant C_ADDR_W : integer := clogb2(G_DEPTH);
	constant C_CNT_W  : integer := clogb2(G_DEPTH + 1);

	type t_mem is array (0 to G_DEPTH-1) of std_logic_vector(G_DATA_WIDTH-1 downto 0);
	signal fifo_mem : t_mem;
	attribute ram_style : string;
	attribute ram_style of fifo_mem : signal is "distributed";

	signal wr_ptr  : unsigned(C_ADDR_W-1 downto 0) := (others => '0');
	signal rd_ptr  : unsigned(C_ADDR_W-1 downto 0) := (others => '0');
	signal mem_cnt : unsigned(C_CNT_W-1 downto 0)  := (others => '0');
	signal mem_nz  : std_logic := '0';   -- registered mem_cnt /= 0
	signal full_s  : std_logic := '0';   -- registered mem_cnt = G_DEPTH

	signal head    : std_logic_vector(G_DATA_WIDTH-1 downto 0);
	signal head_v  : std_logic := '0';

	signal mem_out   : std_logic_vector(G_DATA_WIDTH-1 downto 0);
	signal pop       : std_logic;
	signal mem_rd    : std_logic;
	signal wr_bypass : std_logic;
	signal wr_mem    : std_logic;
	signal valid_s   : std_logic;

begin

	mem_out <= fifo_mem(to_integer(rd_ptr));

	GEN_REG: if G_OUT_REG generate
		signal head_free : std_logic;
	begin
		valid_s   <= head_v;
		pop       <= i_rd_en and head_v;
		head_free <= (not head_v) or pop;
		mem_rd    <= head_free and mem_nz;
		wr_bypass <= i_wr_en and head_free and not mem_nz;
		o_rd_data <= head;

		PROC_HEAD: process(i_clk)
		begin
			if rising_edge(i_clk) then
				if head_free = '1' then
					if mem_nz = '1' then
						head <= mem_out;
					else
						head <= i_wr_data;
					end if;
				end if;
				if i_reset = '1' then
					head_v <= '0';
				elsif head_free = '1' then
					head_v <= mem_nz or i_wr_en;
				end if;
			end if;
		end process PROC_HEAD;
	end generate GEN_REG;

	GEN_ASYNC: if not G_OUT_REG generate
		valid_s   <= mem_nz;
		pop       <= i_rd_en and mem_nz;
		mem_rd    <= pop;
		wr_bypass <= '0';
		o_rd_data <= mem_out;
	end generate GEN_ASYNC;

	wr_mem <= i_wr_en and not wr_bypass and ((not full_s) or mem_rd);

	-- synthesis translate_off
	PROC_OVERFLOW_CHECK: process(i_clk)
	begin
		if rising_edge(i_clk) then
			if i_reset = '0' then
				assert not (i_wr_en = '1' and wr_bypass = '0' and wr_mem = '0')
					report "fifo_lut: write to a full FIFO, word dropped"
					severity error;
			end if;
		end if;
	end process PROC_OVERFLOW_CHECK;
	-- synthesis translate_on

	PROC_MEM: process(i_clk)
	begin
		if rising_edge(i_clk) then
			if wr_mem = '1' then
				fifo_mem(to_integer(wr_ptr)) <= i_wr_data;
			end if;
		end if;
	end process PROC_MEM;

	PROC_CTRL: process(i_clk)
		variable v_cnt : unsigned(C_CNT_W-1 downto 0);
	begin
		if rising_edge(i_clk) then
			if i_reset = '1' then
				wr_ptr  <= (others => '0');
				rd_ptr  <= (others => '0');
				mem_cnt <= (others => '0');
				mem_nz  <= '0';
				full_s  <= '0';
			else
				if wr_mem = '1' then
					if wr_ptr = G_DEPTH-1 then
						wr_ptr <= (others => '0');
					else
						wr_ptr <= wr_ptr + 1;
					end if;
				end if;
				if mem_rd = '1' then
					if rd_ptr = G_DEPTH-1 then
						rd_ptr <= (others => '0');
					else
						rd_ptr <= rd_ptr + 1;
					end if;
				end if;
				v_cnt := mem_cnt;
				if wr_mem = '1' and mem_rd = '0' then
					v_cnt := mem_cnt + 1;
				elsif mem_rd = '1' and wr_mem = '0' then
					v_cnt := mem_cnt - 1;
				end if;
				mem_cnt <= v_cnt;
				if v_cnt /= 0 then mem_nz <= '1'; else mem_nz <= '0'; end if;
				if v_cnt = G_DEPTH then full_s <= '1'; else full_s <= '0'; end if;
			end if;
		end if;
	end process PROC_CTRL;

	o_rd_valid <= valid_s;
	o_full     <= full_s;

end architecture rtl;
