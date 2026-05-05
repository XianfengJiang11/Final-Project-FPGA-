library IEEE;
use IEEE.STD_LOGIC_1164.ALL;
use IEEE.NUMERIC_STD.ALL;

library work;
use work.Bus_Interface_Common.all;

entity PI_Buck is
    Port (
        clk     : in  STD_LOGIC;
        rst     : in  STD_LOGIC;
        Data    : INOUT std_logic_vector(15 downto 0);
        Addr    : OUT std_logic_vector(15 downto 0);
        Xrqst   : OUT std_logic;
        XDat    : IN  std_logic;
        YDat    : OUT std_logic;
        BusRqst : OUT std_logic;
        BusCtrl : IN  std_logic
    );
end PI_Buck;

architecture Behavioral of PI_Buck is

    type state_type is (S0,S1,S2,S3,S4,S5,S6,S7,S8,S9,S10,S11,S12);
    signal CS_Bus, NS_Bus: state_type := S0;

    component Std_Counter is
        generic (
            Width : integer
        );
        port (
            INC, rst, clk: in std_logic;
            Count: out STD_LOGIC_VECTOR(Width-1 downto 0)
        );
    end component;

    component Bus_Int is
        PORT(
            clk     : IN  std_logic;
            rst     : IN  std_logic;
            DataIn  : IN  std_logic_vector(15 downto 0);
            DataOut : OUT std_logic_vector(15 downto 0);
            AddrIn  : IN  std_logic_vector(15 downto 0);
            WE      : IN  std_logic;
            RE      : IN  std_logic;
            Busy    : OUT std_logic;
            Data    : INOUT std_logic_vector(15 downto 0);
            Addr    : OUT std_logic_vector(15 downto 0);
            Xrqst   : OUT std_logic;
            XDat    : IN  std_logic;
            YDat    : OUT std_logic;
            BusRqst : OUT std_logic;
            BusCtrl : IN  std_logic
        );
    end component;

    constant Loop_Delay : STD_LOGIC_VECTOR(15 downto 0) := X"0FDE";
    constant Command_Max : signed(31 downto 0) := to_signed(3840, 32);
    constant Command_Min : signed(31 downto 0) := to_signed(0, 32);
    constant Accum_Max   : signed(31 downto 0) := to_signed(804143104, 32);

    constant Raw_Setpoint_Threshold : unsigned(15 downto 0) := to_unsigned(4095, 16);
    constant Raw_Setpoint_ADC_Max   : unsigned(31 downto 0) := to_unsigned(2464, 32);

    signal Bus_Int1_WE, Bus_Int1_RE, Bus_Int1_Busy: STD_LOGIC := '0';
    signal Bus_Int1_DataIn, Bus_Int1_DataOut, Bus_Int1_AddrIn: STD_LOGIC_VECTOR(15 downto 0) := (others => '0');

    signal Bus_Cnt_rst, Bus_Cnt_INC: STD_LOGIC := '0';
    signal Bus_Cnt_Out: STD_LOGIC_VECTOR(15 downto 0) := (others => '0');

    signal LD_Meas, LD_Setpoint, LD_Error, LD_PI, LD_Command: STD_LOGIC := '0';

    signal Meas_In, Setpoint_In, Setpoint_ADC, Command_Out: STD_LOGIC_VECTOR(15 downto 0) := (others => '0');

    signal Error_Reg, P_Reg, I_Reg, I_Accum: signed(31 downto 0) := (others => '0');

    function sat_u16(value: signed(31 downto 0); max_value: signed(31 downto 0)) return std_logic_vector is
    begin
        if value < Command_Min then
            return X"0000";
        elsif value > max_value then
            return std_logic_vector(max_value(15 downto 0));
        else
            return std_logic_vector(value(15 downto 0));
        end if;
    end function;

begin

    Bus_Cnt: Std_Counter
    generic map (
        Width => 16
    )
    port map (
        clk   => clk,
        rst   => Bus_Cnt_rst,
        INC   => Bus_Cnt_INC,
        Count => Bus_Cnt_Out
    );

    Bus_Int1: Bus_Int
    port map (
        clk     => clk,
        rst     => rst,
        DataIn  => Bus_Int1_DataIn,
        DataOut => Bus_Int1_DataOut,
        AddrIn  => Bus_Int1_AddrIn,
        WE      => Bus_Int1_WE,
        RE      => Bus_Int1_RE,
        Busy    => Bus_Int1_Busy,
        Data    => Data,
        Addr    => Addr,
        Xrqst   => Xrqst,
        XDat    => XDat,
        YDat    => YDat,
        BusRqst => BusRqst,
        BusCtrl => BusCtrl
    );

    Reg_Proc: process
        variable i_sum          : signed(31 downto 0);
        variable control_sum    : signed(31 downto 0);
        variable raw_setpoint   : unsigned(31 downto 0);
        variable scaled_setpoint: unsigned(31 downto 0);
    begin
        wait until clk'event and clk = '1';

        if rst = '0' then
            Meas_In      <= (others => '0');
            Setpoint_In  <= (others => '0');
            Setpoint_ADC <= (others => '0');
            Command_Out  <= (others => '0');
            Error_Reg    <= (others => '0');
            P_Reg        <= (others => '0');
            I_Reg        <= (others => '0');
            I_Accum      <= (others => '0');

        else
            if LD_Meas = '1' then
                Meas_In <= Bus_Int1_DataOut;
            end if;

            if LD_Setpoint = '1' then
                Setpoint_In <= Bus_Int1_DataOut;

                if unsigned(Bus_Int1_DataOut) > Raw_Setpoint_Threshold then
                    raw_setpoint := resize(unsigned(Bus_Int1_DataOut), 32);

                    scaled_setpoint := shift_right(raw_setpoint, 5) +
                                       shift_right(raw_setpoint, 7) -
                                       shift_right(raw_setpoint, 10);

                    if scaled_setpoint > Raw_Setpoint_ADC_Max then
                        Setpoint_ADC <= std_logic_vector(Raw_Setpoint_ADC_Max(15 downto 0));
                    else
                        Setpoint_ADC <= std_logic_vector(resize(scaled_setpoint, 16));
                    end if;
                else
                    Setpoint_ADC <= Bus_Int1_DataOut;
                end if;
            end if;

            if LD_Error = '1' then
                Error_Reg <= signed(resize(unsigned(Setpoint_ADC), 32)) -
                             signed(resize(unsigned(Meas_In), 32));
            end if;

            if LD_PI = '1' then
                P_Reg <= shift_right(Error_Reg, 4);              -- Kp = 1/16 
                i_sum := I_Accum + shift_right(Error_Reg, 1);   -- Ki = 1/2

                if i_sum < Command_Min then
                    I_Accum <= Command_Min;
                    I_Reg   <= Command_Min;
                elsif i_sum > Accum_Max then
                    I_Accum <= Accum_Max;
                    I_Reg   <= shift_right(Accum_Max, 14);
                else
                    I_Accum <= i_sum;
                    I_Reg   <= shift_right(i_sum, 14);
                end if;
            end if;

            if LD_Command = '1' then
                control_sum := P_Reg + I_Reg;
				--control_sum := I_Reg;
				
				if control_sum > to_signed(49151, 32) then
				    command_Out <= x"BFFF"; --max duty = 1500
				elsif control_sum < to_signed(0, 32)then
				    command_Out <= x"0000";
				else
				    command_Out <= std_logic_vector(control_sum(15 downto 0));
				end if;
            end if;
        end if;
    end process;

    NSL_Bus: process(CS_Bus, Bus_Cnt_Out, Bus_Int1_Busy, Bus_Int1_DataOut, Command_Out)
    begin
        NS_Bus <= S0;

        Bus_Int1_AddrIn <= (others => '0');
        Bus_Int1_DataIn <= (others => '0');
        Bus_Int1_RE     <= '0';
        Bus_Int1_WE     <= '0';

        Bus_Cnt_rst <= '1';
        Bus_Cnt_INC <= '0';

        LD_Meas     <= '0';
        LD_Setpoint <= '0';
        LD_Error    <= '0';
        LD_PI       <= '0';
        LD_Command  <= '0';

        case CS_Bus is

            when S0 =>
                Bus_Cnt_rst <= '0';
                NS_Bus <= S1;

            when S1 =>
                if unsigned(Bus_Cnt_Out) < unsigned(Loop_Delay) then
                    Bus_Cnt_INC <= '1';
                    NS_Bus <= S1;
                else
                    NS_Bus <= S2;
                end if;

            when S2 =>
                if Bus_Int1_Busy = '1' then
                    NS_Bus <= S2;
                else
                    NS_Bus <= S3;
                end if;

            when S3 =>
                Bus_Int1_AddrIn <= Addr_ADC1;
                Bus_Int1_RE <= '1';
                NS_Bus <= S4;

            when S4 =>
                if Bus_Int1_Busy = '1' then
                    NS_Bus <= S4;
                else
                    LD_Meas <= '1';
                    NS_Bus <= S5;
                end if;

            when S5 =>
                Bus_Int1_AddrIn <= Addr_Buck_SP;
                Bus_Int1_RE <= '1';
                NS_Bus <= S6;

            when S6 =>
                if Bus_Int1_Busy = '1' then
                    NS_Bus <= S6;
                else
                    LD_Setpoint <= '1';
                    NS_Bus <= S7;
                end if;

            when S7 =>
                LD_Error <= '1';
                NS_Bus <= S8;

            when S8 =>
                LD_PI <= '1';
                NS_Bus <= S9;

            when S9 =>
                LD_Command <= '1';
                NS_Bus <= S10;

            when S10 =>
                if Bus_Int1_Busy = '1' then
                    NS_Bus <= S10;
                else
                    NS_Bus <= S11;
                end if;

            when S11 =>
                Bus_Int1_AddrIn <= Addr_Buck_DC;
                Bus_Int1_DataIn <= Command_Out;
                Bus_Int1_WE <= '1';
                NS_Bus <= S12;

            when S12 =>
                if Bus_Int1_Busy = '1' then
                    NS_Bus <= S12;
                else
                    NS_Bus <= S0;
                end if;

            when others =>
                NS_Bus <= S0;

        end case;
    end process;

    sync_States: process
    begin
        wait until clk'event and clk = '1';

        if rst = '0' then
            CS_Bus <= S0;
        else
            CS_Bus <= NS_Bus;
        end if;
    end process;

end Behavioral;