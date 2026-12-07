library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.fixed_pkg.all;
use ieee.fixed_float_types.all;

library work;
use work.mr_fft_pkg.all;        -- t_cmplx_twiddle
use work.twiddle_pkg.all;   -- t_config_arr, t_coef_rom, f_grp_*

-- Grouped twiddle ROM.
--
-- a block ROM whose depth is not a power of two is split into a 2^k part and
-- the rest when that needs fewer block RAMs (C_SPLIT, Vivado rounds each depth
-- up to a power of two). the parts are selected by address bit k after the read.
--
-- one octant table per divisibility-maximal size M of the slot (virtual size
-- V = lcm(M, 4), so every table is an octant table). a config of size N reads
-- the table of a master with N | M at exponent k*V/N. with G_PRESCALED the
-- caller already gives k*V/N (stage accumulates with the stride), else the ROM
-- multiplies (unit TB only).
--
-- pipeline (REGISTERED = true), unchanged from the per-N ROM:
--   0a conjugate fold, 0b quarter fold, 0c octant fold + base add,
--   0d address register, 1 ROM read, 1b optional BRAM output register,
--   2 reconstruct. latency 5 (+1 with G_OUTPUT_REG).
entity twiddle_rom is
    generic (
        CONFIGS    : t_config_arr;
        SEL_WIDTH  : natural := 6;
        K_WIDTH    : natural := 12;                    -- >= clog2(max V)
        REGISTERED : boolean := true;
        G_OUTPUT_REG : boolean := false;
        G_ROM_STYLE : string := "auto";
        G_PRESCALED : boolean := false
    );
    port (
        i_clk        : in  std_logic := '0';
        i_config_sel : in  std_logic_vector(SEL_WIDTH-1 downto 0);
        i_k          : in  std_logic_vector(K_WIDTH-1 downto 0);
        o_twiddle    : out t_cmplx_twiddle
    );
end entity;

architecture rtl of twiddle_rom is
    constant C_ROM_INIT : t_slv_rom := f_grp_rom(CONFIGS);
    constant C_LEN      : natural   := C_ROM_INIT'length;

    -- block RAM cost of a depth in half tiles (RAMB18 = 1, RAMB36 = 2) for a
    -- 36-bit word, as Vivado maps it by default on 7-series: depth rounded up
    -- to a power of two, side-by-side width split (see scripts/bram_estimate.py)
    function f_half_tiles(d : natural) return natural is
        variable p : natural := 1;
    begin
        while p < d loop p := p * 2; end loop;
        if    p <= 512   then return 1;    -- 1 x RAMB18 512x36
        elsif p <= 1024  then return 2;    -- 1 x RAMB36 1Kx36
        elsif p <= 2048  then return 4;    -- 2 x RAMB36 2Kx18
        elsif p <= 4096  then return 8;    -- 4 x RAMB36 4Kx9
        elsif p <= 8192  then return 18;   -- 9 x RAMB36 8Kx4
        elsif p <= 16384 then return 36;   -- 18 x RAMB36 16Kx2
        else                  return 72;   -- 36 x RAMB36 32Kx1
        end if;
    end function;

    -- power-of-two split: a block ROM of a depth that is not a power of two
    -- is stored as a low part of S = 2^k words and a high part of C_LEN - S
    -- words, when that needs fewer block RAMs (UG906). 0 = no split.
    function f_split return natural is
        variable s : natural := 1;
    begin
        if not REGISTERED or G_ROM_STYLE /= "block" or C_LEN <= 512 then
            return 0;
        end if;
        while s * 2 < C_LEN loop s := s * 2; end loop;   -- largest 2^k < C_LEN
        if s * 2 = C_LEN then
            return 0;                                     -- already a power of two
        end if;
        if f_half_tiles(s) + f_half_tiles(C_LEN - s) < f_half_tiles(C_LEN) then
            return s;
        end if;
        return 0;
    end function;
    constant C_SPLIT : natural := f_split;

    attribute rom_style : string;
    constant C_BASE : t_natarr  := f_grp_base(CONFIGS);
    constant C_VV   : t_natarr  := f_grp_vn(CONFIGS);
    constant C_ST   : t_natarr  := f_grp_stride(CONFIGS);
    constant C_MAXV : natural   := f_grp_max_v(CONFIGS);
    constant C_WW   : natural    := maximum(i_k'length, clogb2(C_MAXV)) + 3;
    constant C_AW   : natural    := maximum(1, f_clog2b(C_ROM_INIT'length));
    constant C_PW   : natural    := maximum(C_WW, C_AW) + 1;
    constant C_HI   : integer    := c_twiddle_int_width - 1;
    constant C_LO   : integer    := -c_twiddle_frac_width;
    constant C_CW   : natural    := c_twiddle_int_width + c_twiddle_frac_width;

    signal base_p          : natural range 0 to C_ROM_INIT'length-1;
    signal st_p            : natural range 0 to C_MAXV;
    signal n_p, n2_p, n4_p : unsigned(C_WW-1 downto 0);
    signal n8_p            : unsigned(C_WW-1 downto 0);
    signal bn4_p           : unsigned(C_PW-1 downto 0);

    signal r1, r1_s    : unsigned(C_WW-1 downto 0);
    signal conj1, conj1_s : std_logic;
    signal r2, r2_s    : unsigned(C_WW-1 downto 0);
    signal conj2, conj2_s : std_logic;
    signal m2, m2_s    : unsigned(1 downto 0);
    signal addr      : unsigned(C_AW-1 downto 0);
    signal conjugate : std_logic;
    signal m         : unsigned(1 downto 0);
    signal addr_r : unsigned(C_AW-1 downto 0);
    signal conj_b : std_logic;
    signal m_b    : unsigned(1 downto 0);
    signal rom_q       : std_logic_vector(c_twiddle_word_w-1 downto 0);
    signal conjugate_q : std_logic;
    signal m_q         : unsigned(1 downto 0);
    signal rom_q2       : std_logic_vector(c_twiddle_word_w-1 downto 0);
    signal conjugate_q2 : std_logic;
    signal m_q2         : unsigned(1 downto 0);
    signal twiddle_c   : t_cmplx_twiddle;
begin

    params_reg_g : if REGISTERED generate
        process (i_clk)
            variable v_sel : natural;
            variable v_N   : unsigned(C_WW-1 downto 0);
        begin
            if rising_edge(i_clk) then
                v_sel  := minimum(to_integer(unsigned(i_config_sel)), CONFIGS'length - 1);
                v_N    := to_unsigned(C_VV(v_sel), C_WW);
                base_p <= C_BASE(v_sel);
                st_p   <= C_ST(v_sel);
                n_p    <= v_N;
                n2_p   <= shift_right(v_N, 1);
                n4_p   <= shift_right(v_N, 2);
                n8_p   <= shift_right(v_N, 3);
                bn4_p  <= to_unsigned(C_BASE(v_sel) + C_VV(v_sel) / 4, C_PW);
            end if;
        end process;
    end generate;

    params_comb_g : if not REGISTERED generate
        process (i_config_sel)
            variable v_sel : natural;
            variable v_N   : unsigned(C_WW-1 downto 0);
        begin
            v_sel  := minimum(to_integer(unsigned(i_config_sel)), CONFIGS'length - 1);
            v_N    := to_unsigned(C_VV(v_sel), C_WW);
            base_p <= C_BASE(v_sel);
            st_p   <= C_ST(v_sel);
            n_p    <= v_N;
            n2_p   <= shift_right(v_N, 1);
            n4_p   <= shift_right(v_N, 2);
            n8_p   <= shift_right(v_N, 3);
            bn4_p  <= to_unsigned(C_BASE(v_sel) + C_VV(v_sel) / 4, C_PW);
        end process;
    end generate;

    -- stage 0a: conjugate fold (k > V/2)
    fold_a : process (i_k, n_p, n2_p, st_p)
        variable v_r : unsigned(C_WW-1 downto 0);
    begin
        if G_PRESCALED then
            v_r := resize(unsigned(i_k), C_WW);
        else
            v_r := to_unsigned((to_integer(unsigned(i_k)) * st_p) mod 2**C_WW, C_WW);
        end if;
        if v_r > n2_p then
            r1    <= n_p - v_r;
            conj1 <= '1';
        else
            r1    <= v_r;
            conj1 <= '0';
        end if;
    end process;

    fold_a_reg_g : if REGISTERED generate
        process (i_clk) begin
            if rising_edge(i_clk) then
                r1_s    <= r1;
                conj1_s <= conj1;
            end if;
        end process;
    end generate;
    fold_a_comb_g : if not REGISTERED generate
        r1_s    <= r1;
        conj1_s <= conj1;
    end generate;

    -- stage 0b: quarter fold (r > V/4), always (V mod 4 = 0)
    fold_b : process (r1_s, conj1_s, n2_p, n4_p)
    begin
        if r1_s > n4_p then
            r2    <= n2_p - r1_s;
            conj2 <= not conj1_s;
            m2    <= "10";
        else
            r2    <= r1_s;
            conj2 <= conj1_s;
            m2    <= "00";
        end if;
    end process;

    fold_b_reg_g : if REGISTERED generate
        process (i_clk) begin
            if rising_edge(i_clk) then
                r2_s    <= r2;
                conj2_s <= conj2;
                m2_s    <= m2;
            end if;
        end process;
    end generate;
    fold_b_comb_g : if not REGISTERED generate
        r2_s    <= r2;
        conj2_s <= conj2;
        m2_s    <= m2;
    end generate;

    -- stage 0c: octant fold (r > V/8) and base add, always
    fold_c : process (r2_s, conj2_s, m2_s, n8_p, base_p, bn4_p)
    begin
        if r2_s > n8_p then
            addr      <= resize(bn4_p - r2_s, C_AW);
            conjugate <= not conj2_s;
            if conj2_s = '1' then m <= m2_s + 1; else m <= m2_s + 3; end if;
        else
            addr      <= resize(to_unsigned(base_p, C_PW) + r2_s, C_AW);
            conjugate <= conj2_s;
            m         <= m2_s;
        end if;
    end process;

    addr_reg_g : if REGISTERED generate
        process (i_clk) begin
            if rising_edge(i_clk) then
                addr_r <= addr;
                conj_b <= conjugate;
                m_b    <= m;
            end if;
        end process;
    end generate;
    addr_comb_g : if not REGISTERED generate
        addr_r <= addr;
        conj_b <= conjugate;
        m_b    <= m;
    end generate;

    -- stage 1 (ROM read) and 1b (optional BRAM output register): flags
    flags_reg_g : if REGISTERED generate
        process (i_clk) begin
            if rising_edge(i_clk) then
                conjugate_q <= conj_b;
                m_q         <= m_b;
            end if;
        end process;
    end generate;
    flags_comb_g : if not REGISTERED generate
        conjugate_q <= conj_b;
        m_q         <= m_b;
    end generate;
    flags_out_reg_g : if G_OUTPUT_REG generate
        process (i_clk) begin
            if rising_edge(i_clk) then
                conjugate_q2 <= conjugate_q;
                m_q2         <= m_q;
            end if;
        end process;
    end generate;
    flags_out_comb_g : if not G_OUTPUT_REG generate
        conjugate_q2 <= conjugate_q;
        m_q2         <= m_q;
    end generate;

    -- stage 1 and 1b: data, one ROM array
    single_g : if C_SPLIT = 0 generate
        -- packed slv words so the read maps to block RAM. kept in a signal with an
        -- initial value, Vivado does not map reads of a constant array onto BRAM.
        signal rom_mem : t_slv_rom(C_ROM_INIT'range) := C_ROM_INIT;
        attribute rom_style of rom_mem : signal is G_ROM_STYLE;
    begin
        read_reg_g : if REGISTERED generate
            process (i_clk) begin
                if rising_edge(i_clk) then
                    -- guard: a wrapped transient address reads nothing
                    if to_integer(addr_r) <= C_LEN - 1 then
                        rom_q <= rom_mem(to_integer(addr_r));
                    end if;
                end if;
            end process;
        end generate;
        read_comb_g : if not REGISTERED generate
            rom_q <= rom_mem(minimum(to_integer(addr_r), C_LEN - 1));
        end generate;
        out_reg_g : if G_OUTPUT_REG generate
            process (i_clk) begin
                if rising_edge(i_clk) then
                    rom_q2 <= rom_q;
                end if;
            end process;
        end generate;
        out_comb_g : if not G_OUTPUT_REG generate
            rom_q2 <= rom_q;
        end generate;
    end generate;

    -- stage 1 and 1b: data, power-of-two split. both parts are read with the
    -- low address bits, address bit k selects after the (optional) output
    -- register, so each part keeps its BRAM output register.
    split_g : if C_SPLIT > 0 generate
        function f_hi_init return t_slv_rom is
            variable r : t_slv_rom(0 to C_LEN - C_SPLIT - 1);
        begin
            for i in r'range loop
                r(i) := C_ROM_INIT(C_ROM_INIT'low + C_SPLIT + i);
            end loop;
            return r;
        end function;
        constant C_K   : natural := f_clog2b(C_SPLIT);
        signal rom_lo  : t_slv_rom(0 to C_SPLIT - 1) := C_ROM_INIT(C_ROM_INIT'low to C_ROM_INIT'low + C_SPLIT - 1);
        signal rom_hi  : t_slv_rom(0 to C_LEN - C_SPLIT - 1) := f_hi_init;
        attribute rom_style of rom_lo : signal is G_ROM_STYLE;
        attribute rom_style of rom_hi : signal is G_ROM_STYLE;
        signal q_lo, q_hi, q_lo2, q_hi2 : std_logic_vector(c_twiddle_word_w-1 downto 0);
        signal sel_q, sel_q2 : std_logic;
    begin
        process (i_clk)
            variable v_lo : natural;
        begin
            if rising_edge(i_clk) then
                v_lo := to_integer(addr_r(C_K - 1 downto 0));
                q_lo <= rom_lo(v_lo);
                -- guard: the high part is shorter than 2^k
                if v_lo <= C_LEN - C_SPLIT - 1 then
                    q_hi <= rom_hi(v_lo);
                end if;
                sel_q <= addr_r(C_K);
            end if;
        end process;
        out_reg_g : if G_OUTPUT_REG generate
            process (i_clk) begin
                if rising_edge(i_clk) then
                    q_lo2  <= q_lo;
                    q_hi2  <= q_hi;
                    sel_q2 <= sel_q;
                end if;
            end process;
        end generate;
        out_comb_g : if not G_OUTPUT_REG generate
            q_lo2  <= q_lo;
            q_hi2  <= q_hi;
            sel_q2 <= sel_q;
        end generate;
        rom_q  <= (others => '0');   -- not used in the split form
        rom_q2 <= q_hi2 when sel_q2 = '1' else q_lo2;
    end generate;

    recon : process (rom_q2, conjugate_q2, m_q2)
        variable a, b, na, nb : sfixed(C_HI downto C_LO);
    begin
        a  := to_sfixed(rom_q2(2*C_CW-1 downto C_CW), C_HI, C_LO);
        b  := to_sfixed(rom_q2(C_CW-1   downto  0), C_HI, C_LO);
        na := resize(-a, C_HI, C_LO, fixed_saturate, fixed_truncate);
        nb := resize(-b, C_HI, C_LO, fixed_saturate, fixed_truncate);
        case m_q2 is
            when "00" =>
                twiddle_c.re <= a;
                twiddle_c.im <= nb when conjugate_q2 = '1' else b;
            when "01" =>
                twiddle_c.re <= b  when conjugate_q2 = '1' else nb;
                twiddle_c.im <= a;
            when "10" =>
                twiddle_c.re <= na;
                twiddle_c.im <= b  when conjugate_q2 = '1' else nb;
            when others =>
                twiddle_c.re <= nb when conjugate_q2 = '1' else b;
                twiddle_c.im <= na;
        end case;
    end process;

    recon_reg_g : if REGISTERED generate
        process (i_clk) begin
            if rising_edge(i_clk) then
                o_twiddle <= twiddle_c;
            end if;
        end process;
    end generate;
    recon_comb_g : if not REGISTERED generate
        o_twiddle <= twiddle_c;
    end generate;

end architecture;
