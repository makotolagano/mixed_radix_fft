library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.fixed_pkg.all;
use ieee.fixed_float_types.all;
use ieee.math_real.all;

library work;
use work.mr_fft_pkg.all;        -- t_cmplx_twiddle, c_twiddle_int_width, c_twiddle_frac_width

-- Twiddle ROM package: builds, at elaboration, one flat ROM with the reduced
-- twiddle set of every config plus per-config base/N/level tables.
-- reduction level: N%4==0 octant (N/8+1 words), even quarter (N/4+1), odd half ((N-1)/2+1).
-- configs with the same N share one block: only the first entry of each N is
-- stored, later entries point their base address at it.
package twiddle_pkg is

    constant c_twiddle_word_w : natural := 2 * (c_twiddle_int_width + c_twiddle_frac_width);

    type t_coef_rom is array (natural range <>) of t_cmplx_twiddle;
    type t_slv_rom  is array (natural range <>) of std_logic_vector(c_twiddle_word_w-1 downto 0);
    type t_natarr   is array (natural range <>) of natural;

    function f_level(N : natural) return natural;                 -- 3=octant,2=quarter,1=half
    function f_bound(N : natural) return natural;                 -- last stored index
    function f_oct_len(cfgs : t_config_arr) return natural;       -- flat ROM length
    function f_oct_rom(cfgs : t_config_arr) return t_slv_rom;    -- flat coefficient ROM
    function f_oct_base(cfgs : t_config_arr) return t_natarr;     -- per-config base address
    function f_oct_N(cfgs : t_config_arr) return t_natarr;
    function f_oct_level(cfgs : t_config_arr) return t_natarr;
    function f_clog2b(n : natural) return natural;
    -- true when an earlier entry of cfgs has the same size as entry i
    function f_is_repeat(cfgs : t_config_arr; i : natural) return boolean;

    -- grouped (master) tables: one octant table per divisibility-maximal size.
    -- every config reads the table of a master size M with N | M at stride
    -- s = V/N, V = lcm(M, 4) (virtual octant size, so every table is level 3).
    function f_grp_v(N : natural) return natural;                 -- lcm(N, 4)
    function f_grp_is_master(cfgs : t_config_arr; i : natural) return boolean;
    function f_grp_master(cfgs : t_config_arr; i : natural) return natural;  -- index of master entry
    function f_grp_len(cfgs : t_config_arr) return natural;
    function f_grp_rom(cfgs : t_config_arr) return t_slv_rom;
    function f_grp_base(cfgs : t_config_arr) return t_natarr;     -- base of the master table
    function f_grp_vn(cfgs : t_config_arr) return t_natarr;       -- V of the master table
    function f_grp_stride(cfgs : t_config_arr) return t_natarr;   -- V / N
    function f_grp_max_v(cfgs : t_config_arr) return natural;
    function f_grp_max_stride(cfgs : t_config_arr) return natural;

end package twiddle_pkg;


package body twiddle_pkg is

    constant HI : integer := c_twiddle_int_width - 1;
    constant LO : integer := -c_twiddle_frac_width;

    function f_level(N : natural) return natural is
    begin
        if    N mod 4 = 0 then return 3;
        elsif N mod 2 = 0 then return 2;
        else                   return 1;
        end if;
    end function;

    function f_bound(N : natural) return natural is
    begin
        if    N mod 4 = 0 then return N / 8;
        elsif N mod 2 = 0 then return N / 4;
        else                   return (N - 1) / 2;
        end if;
    end function;

    function f_is_repeat(cfgs : t_config_arr; i : natural) return boolean is
    begin
        for j in cfgs'low to i - 1 loop
            if cfgs(j).size = cfgs(i).size then
                return true;
            end if;
        end loop;
        return false;
    end function;

    function f_oct_len(cfgs : t_config_arr) return natural is
        variable s : natural := 0;
    begin
        for i in cfgs'range loop
            if not f_is_repeat(cfgs, i) then
                s := s + f_bound(cfgs(i).size) + 1;
            end if;
        end loop;
        return s;
    end function;

    function f_oct_rom(cfgs : t_config_arr) return t_slv_rom is
        variable rom_len: natural := f_oct_len(cfgs);
        variable rom    : t_slv_rom(0 to rom_len-1);
        variable idx    : natural := 0;
        variable N      : natural;
        variable twiddle_re, twiddle_im : std_logic_vector(c_twiddle_word_w/2-1 downto 0);
    begin
        for i in cfgs'range loop
            next when f_is_repeat(cfgs, i);
            N := cfgs(i).size;
            for ni in 0 to f_bound(N) loop
                -- round-to-nearest code, then place exactly on the sfixed grid
                twiddle_re := std_logic_vector(to_signed(integer(round( cos(MATH_2_PI * real(ni) / real(N)) * real(2 ** c_twiddle_frac_width))), c_twiddle_word_w/2));
                twiddle_im := std_logic_vector(to_signed(integer(round(-sin(MATH_2_PI * real(ni) / real(N)) * real(2 ** c_twiddle_frac_width))), c_twiddle_word_w/2));
                rom(idx) := twiddle_re & twiddle_im;
                idx := idx + 1;
            end loop;
        end loop;
        return rom;
    end function;

    function f_oct_base(cfgs : t_config_arr) return t_natarr is
        variable b   : t_natarr(cfgs'range);
        variable idx : natural := 0;
    begin
        for i in cfgs'range loop
            b(i) := idx;
            -- a repeated N reuses the block of its first occurrence
            for j in cfgs'low to i - 1 loop
                if cfgs(j).size = cfgs(i).size then
                    b(i) := b(j);
                    exit;
                end if;
            end loop;
            if not f_is_repeat(cfgs, i) then
                idx := idx + f_bound(cfgs(i).size) + 1;
            end if;
        end loop;
        return b;
    end function;

    function f_oct_N(cfgs : t_config_arr) return t_natarr is
        variable a : t_natarr(cfgs'range);
    begin
        for i in cfgs'range loop a(i) := cfgs(i).size; end loop;
        return a;
    end function;

    function f_oct_level(cfgs : t_config_arr) return t_natarr is
        variable a : t_natarr(cfgs'range);
    begin
        for i in cfgs'range loop a(i) := f_level(cfgs(i).size); end loop;
        return a;
    end function;

    function f_clog2b(n : natural) return natural is
        variable r : natural := 0;
        variable v : natural := 1;
    begin
        while v < n loop v := v * 2; r := r + 1; end loop;
        return r;
    end function;

    function f_grp_v(N : natural) return natural is
    begin
        if    N mod 4 = 0 then return N;
        elsif N mod 2 = 0 then return 2 * N;
        else                   return 4 * N;
        end if;
    end function;

    -- first entry of a size that divides no other (larger) size of the table
    function f_grp_is_master(cfgs : t_config_arr; i : natural) return boolean is
    begin
        if f_is_repeat(cfgs, i) then
            return false;
        end if;
        for j in cfgs'range loop
            if cfgs(j).size /= cfgs(i).size and cfgs(j).size mod cfgs(i).size = 0 then
                return false;
            end if;
        end loop;
        return true;
    end function;

    function f_grp_master(cfgs : t_config_arr; i : natural) return natural is
    begin
        for j in cfgs'range loop
            if f_grp_is_master(cfgs, j) and cfgs(j).size mod cfgs(i).size = 0 then
                return j;
            end if;
        end loop;
        return i;   -- not reached
    end function;

    function f_grp_len(cfgs : t_config_arr) return natural is
        variable s : natural := 0;
    begin
        for i in cfgs'range loop
            if f_grp_is_master(cfgs, i) then
                s := s + f_grp_v(cfgs(i).size) / 8 + 1;
            end if;
        end loop;
        return s;
    end function;

    function f_grp_rom(cfgs : t_config_arr) return t_slv_rom is
        variable rom_len: natural := f_grp_len(cfgs);
        variable rom    : t_slv_rom(0 to rom_len-1);
        variable idx    : natural := 0;
        variable V      : natural;
        variable twiddle_re, twiddle_im : std_logic_vector(c_twiddle_word_w/2-1 downto 0);
    begin
        for i in cfgs'range loop
            next when not f_grp_is_master(cfgs, i);
            V := f_grp_v(cfgs(i).size);
            for ni in 0 to V / 8 loop
                twiddle_re := std_logic_vector(to_signed(integer(round( cos(MATH_2_PI * real(ni) / real(V)) * real(2 ** c_twiddle_frac_width))), c_twiddle_word_w/2));
                twiddle_im := std_logic_vector(to_signed(integer(round(-sin(MATH_2_PI * real(ni) / real(V)) * real(2 ** c_twiddle_frac_width))), c_twiddle_word_w/2));
                rom(idx) := twiddle_re & twiddle_im;
                idx := idx + 1;
            end loop;
        end loop;
        return rom;
    end function;

    function f_grp_base(cfgs : t_config_arr) return t_natarr is
        variable mb  : t_natarr(cfgs'range) := (others => 0);
        variable b   : t_natarr(cfgs'range);
        variable idx : natural := 0;
    begin
        for i in cfgs'range loop
            if f_grp_is_master(cfgs, i) then
                mb(i) := idx;
                idx := idx + f_grp_v(cfgs(i).size) / 8 + 1;
            end if;
        end loop;
        for i in cfgs'range loop
            b(i) := mb(f_grp_master(cfgs, i));
        end loop;
        return b;
    end function;

    function f_grp_vn(cfgs : t_config_arr) return t_natarr is
        variable a : t_natarr(cfgs'range);
    begin
        for i in cfgs'range loop a(i) := f_grp_v(cfgs(f_grp_master(cfgs, i)).size); end loop;
        return a;
    end function;

    function f_grp_stride(cfgs : t_config_arr) return t_natarr is
        variable a : t_natarr(cfgs'range);
    begin
        for i in cfgs'range loop
            a(i) := f_grp_v(cfgs(f_grp_master(cfgs, i)).size) / cfgs(i).size;
        end loop;
        return a;
    end function;

    function f_grp_max_v(cfgs : t_config_arr) return natural is
        variable m : natural := 1;
    begin
        for i in cfgs'range loop m := maximum(m, f_grp_v(cfgs(i).size)); end loop;
        return m;
    end function;

    function f_grp_max_stride(cfgs : t_config_arr) return natural is
        constant st : t_natarr(cfgs'range) := f_grp_stride(cfgs);
        variable m  : natural := 1;
    begin
        for i in cfgs'range loop m := maximum(m, st(i)); end loop;
        return m;
    end function;

end package body twiddle_pkg;
