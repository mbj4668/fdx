%%% Library functions for decoding Garmin Nexus Fast Data eXchange protocol.
%%%
%%% The protocol sends a stream of frames, with 0x81 as end of frame
%%% marker.
%%%
%%%  0                   1                   2                   3
%%%  0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1 2 3 4 5 6 7 8 9 0 1
%%% +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
%%% |       Id      |    DataLen    |   HdrChkSum   |     Data0     |
%%% +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
%%% |      ...  (DataLen bytes)     |   DataChkSum  |     0x81      |
%%% +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
%%%
%%%   Id is one byte that identifies the message type.
%%%   HdrChkSum is (Id xor DataLen).
%%%   DataChkSum is (0 xor Data0 xor Data1 xor ...).
-module(fdx).

-export([msg_info/1]).
-export([fmt_msg/1, fmt_ms_time/1]).
-export([decode/1]).

-export_type([msg/0, msg_info/0, field_type/0]).

-type msg() :: {MsgName :: atom(), [FieldValue :: term()]}.
-type msg_info() :: [{FieldName :: atom(), field_type()}].
-type field_type() ::
    %% int => FieldValue :: integer() | 'Unknown'
    %% The value is Resolution * FieldValue, printed with Decimals decimals
    {int, Resolution :: number(), Decimals :: non_neg_integer(), Unit :: atom()}
    %% float => FieldValue :: float()
    | {float, Unit :: atom()}
    %% time_of_day => FieldValue :: integer() | 'Unknown'
    | time_of_day
    %% date => FieldValue :: {YYYY,MM,DD} | 'Unknown'
    | date
    %% duration => FieldValue :: integer() (seconds) | 'Unknown'
    | duration
    %% undefined => FieldValue :: term(), printed as is
    | undefined.

-define(END, 16#81).

%% Decodes the first frame in Bin.
%% Returns {Msg, Rest}, where Msg is {error, Reason, Bytes} if the frame
%% could not be decoded, or need_more if Bin doesn't hold a complete frame.
-spec decode(Bin :: binary()) ->
    {ok, msg(), binary()}
    | {error, {bad_data_checksum | bad_framing, binary()}, binary()}
    | need_more.
decode(<<?END, Rest/binary>>) ->
    %% stray end marker (e.g., at the start of a stream); skip it
    decode(Rest);
decode(<<Id, Len, Chk0, Rest/binary>> = Buf) when Chk0 == (Id bxor Len) ->
    case Rest of
        <<Data:Len/binary, Chk1, ?END, T/binary>> ->
            case binxor(Data) of
                Chk1 ->
                    {ok, decode_msg(Id, Data), T};
                _Else ->
                    {error, {bad_data_checksum, <<Id, Len, Chk0, Data/binary, Chk1>>}, T}
            end;
        _ when byte_size(Rest) >= Len + 2 ->
            %% header checksum matched by accident; not a real frame
            resync(Buf);
        _ ->
            need_more
    end;
decode(Data) when byte_size(Data) < 6 ->
    need_more;
decode(Data) ->
    resync(Data).

%% We're out of sync; skip everything up to and including the first
%% END marker.
resync(Data) ->
    case binary:split(Data, <<?END>>) of
        [Garbage, Rest] ->
            {error, {bad_framing, Garbage}, Rest};
        _ ->
            need_more
    end.

%% Message decoders.
%%
%% Field meanings, scaling and units were found by correlating raw
%% fields in Nexus Race '.nxb' files with the '.csv' file that Nexus
%% Race exported from the same session.  Speeds over
%% water/ground are in knots, wind speeds in m/s.
%%
%% Angles: a full circle is 65536.  Directions (HDG, COG, ...) are
%% unsigned (0..360), relative angles (AWA, TWA, heel, ...) are signed.
%% Angles have no "no data" value of their own: every raw value is a
%% valid angle (0xffff is 359.995 deg, or -1 count if signed).  In a
%% message with a magnitude (speed, distance), the angles are 'Unknown'
%% when the magnitude is.
%%
%% Frame rates below are from a typical log (Hz, approximate).
decode_msg(16#00, <<BSP:16/little>>) ->
    %% 2 Hz.  Boat speed through water, 0.01 kn (0xffff = no data).
    {fdxBoatSpeed, [chk_exception_int(16#ffff, BSP)]};
decode_msg(16#01, <<AWS0:16/little, AWA:16/little-signed>>) ->
    AWS = chk_exception_int(16#ffff, AWS0),
    %% 4 Hz.  AWS: unit 0.01 m/s (0xffff = no data).
    %% AWA: signed, negative = port.
    {fdxApparentWind, [AWS, angle_if(AWS, AWA)]};
decode_msg(16#02, <<HDG:16/little, X>>) ->
    %% 5 Hz.  True heading (the csv's HDC, which Nexus Race describes
    %% as "Heading Compass course (True)").
    %% X is always 0x81 (sic!).
    {fdxHeading, [HDG, X]};
decode_msg(16#04, <<Log:24/little>>) ->
    %% 1 Hz.  Total log, 0.01 nm (0xffffff = no data).
    {fdxLog, [chk_exception_int(16#ffffff, Log)]};
decode_msg(16#05, <<Pitch:16/little-signed>>) ->
    %% 2.5 Hz.  Pitch.
    {fdxPitch, [Pitch]};
decode_msg(16#06, <<Heel:16/little-signed>>) ->
    %% 2.5 Hz.  Heel, negative = port.
    {fdxHeel, [Heel]};
decode_msg(16#07, <<Depth:16/little, X>>) ->
    %% 3 Hz.  Depth, 0.01 m.  X is always 0x36 (0x37 seen a few times).
    {fdxDepth, [chk_exception_int(16#ffff, Depth), X]};
decode_msg(16#08, <<Temp:8/signed>>) ->
    %% 1 Hz.  Water temperature, whole degrees C.
    {fdxWaterTemp, [Temp]};
decode_msg(16#0d, <<Rudder:16/little-signed>>) ->
    %% 5 Hz.  UNVERIFIED: rudder angle.  Always ffff in the logs we
    %% have (no rudder sensor), and Nexus Race's csv shows RDR as
    %% -0.0055 deg = -1 * 360 / 65536, i.e., it decodes ffff as a
    %% signed angle.  Here ffff is treated as no data.
    {fdxRudder, [chk_exception_int(-1, Rudder)]};
decode_msg(16#10, <<DMG0:16/little, CMG:16/little>>) ->
    %% 1 Hz.  Distance made good (0.01 nm) and course made good.
    %% DMG 0xffff = no data.
    DMG = chk_exception_int(16#ffff, DMG0),
    {fdxMadeGood, [DMG, angle_if(DMG, CMG)]};
decode_msg(16#11, <<VMG:16/little-signed>>) ->
    %% 1.3 Hz.  VMG (to wind), 0.01 kn.
    {fdxVMG, [chk_exception_int(-16#8000, VMG)]};
decode_msg(16#12, <<TWS0:16/little, TWA:16/little-signed>>) ->
    %% 4 Hz.  True wind.
    TWS = chk_exception_int(16#ffff, TWS0),
    {fdxTrueWind, [TWS, angle_if(TWS, TWA)]};
decode_msg(16#13, <<Var:16/little-signed>>) ->
    %% 0.25 Hz.  Magnetic variation.
    {fdxVariation, [Var]};
decode_msg(16#14, <<TBS:16/little>>) ->
    %% Target boat speed, 0.01 kn (0xffff = no data).
    {fdxTargetBoatSpeed, [chk_exception_int(16#ffff, TBS)]};
decode_msg(16#17, <<WCV:16/little-signed, H, M, S>>) ->
    %% 0.5 Hz.  Waypoint closing velocity (0.01 kn), and time to
    %% waypoint (hours, minutes, seconds).  No data: 0080ffffff.
    TTG =
        if
            M < 60, S < 60 -> H * 3600 + M * 60 + S;
            true -> 'Unknown'
        end,
    {fdxWaypointETA, [chk_exception_int(-16#8000, WCV), TTG]};
decode_msg(16#20, <<LatDeg, LatMin:16/little, LonDeg, LonMin:16/little, F1, F2>>) ->
    %% 2 Hz.  GPS position.  Degrees + 0.001 minutes.
    %% F1 is 0xe0 (sometimes 0xe1, 0xe8) with fix, 0x00 without.
    %% F2 is 0x00 or 0xff.  FIXME: hemisphere bits not known (all data
    %% is N/E).  LatDeg 0xff = no data.
    if
        LatDeg == 16#ff ->
            {fdxPosition, ['Unknown', 'Unknown', F1, F2]};
        true ->
            {fdxPosition, [LatDeg + LatMin / 60000, LonDeg + LonMin / 60000, F1, F2]}
    end;
decode_msg(16#21, <<SOG0:16/little, COG:16/little>>) ->
    %% 1 Hz.  GPS SOG (0.01 kn) and COG.  SOG 0xffff = no data.
    SOG = chk_exception_int(16#ffff, SOG0),
    {fdxSogCog, [SOG, angle_if(SOG, COG)]};
decode_msg(16#22, <<BTW:16/little, CTS:16/little, DTW0:24/little>>) ->
    %% 0.5 Hz.  Bearing and distance to waypoint (DTW in 0.001 nm), and
    %% course to steer.  DTW 0xffffff = no data.
    DTW = chk_exception_int(16#ffffff, DTW0),
    {fdxWaypoint, [angle_if(DTW, BTW), angle_if(DTW, CTS), DTW]};
decode_msg(16#23, <<X:16/little, XTE:24/little-signed>>) ->
    %% 0.5 Hz.  Cross track error, 0.001 nm.  X is always 0xffff.
    %% No data: ffff000080.
    {fdxXTE, [X, chk_exception_int(-16#800000, XTE)]};
decode_msg(16#24, <<H, M, S, Day, Month, Year, X>>) ->
    %% 1 Hz.  GPS time (UTC) and date.  Day, Month, Year are 0xff if
    %% not known.  Year is years since 1992.  X is always 2.
    %% Without GPS fix, all of H, M, S, Day, Month, Year are 0xff, but
    %% the message is still sent every second.
    Time =
        if
            H < 24, M < 60, S < 60 -> H * 3600 + M * 60 + S;
            true -> 'Unknown'
        end,
    Date =
        if
            %% this also rejects the GPS default before fix (31/12/253)
            Day >= 1, Day =< 31, Month >= 1, Month =< 12, Year =< 100 ->
                {1992 + Year, Month, Day};
            true ->
                'Unknown'
        end,
    {fdxTime, [Time, Date, X]};
decode_msg(16#25, <<Set:16/little, Drift0:16/little>>) ->
    %% 0.5 Hz.  Current: set and drift (0.01 kn).  Drift 0xffff = no data.
    Drift = chk_exception_int(16#ffff, Drift0),
    {fdxCurrent, [angle_if(Drift, Set), Drift]};
decode_msg(16#27, <<From, To>>) ->
    %% 1 Hz.  Route: from/to waypoint numbers (the csv's DST is To).
    %% ffff = no route.
    {fdxRouteLeg, [chk_exception_int(16#ff, From), chk_exception_int(16#ff, To)]};
decode_msg(Id, Data) ->
    {unknown, [Id, Data]}.

%% Returns the names and types of the fields in a message, in the same
%% order as the values in the decoded message.
-define(ANGLE, {int, 360 / 65536, 1, deg}).
-spec msg_info(MsgName :: atom()) -> msg_info().
msg_info(fdxBoatSpeed) ->
    [{bsp, {int, 0.01, 2, kn}}];
msg_info(fdxApparentWind) ->
    [{aws, {int, 0.01, 2, 'm/s'}}, {awa, ?ANGLE}];
msg_info(fdxHeading) ->
    [{hdg, ?ANGLE}, {x, undefined}];
msg_info(fdxLog) ->
    [{log, {int, 0.01, 2, nm}}];
msg_info(fdxPitch) ->
    [{pitch, ?ANGLE}];
msg_info(fdxHeel) ->
    [{heel, ?ANGLE}];
msg_info(fdxDepth) ->
    [{depth, {int, 0.01, 2, m}}, {x, undefined}];
msg_info(fdxWaterTemp) ->
    [{temp, {int, 1, 0, 'C'}}];
msg_info(fdxRudder) ->
    [{rudder, ?ANGLE}];
msg_info(fdxMadeGood) ->
    [{dmg, {int, 0.01, 2, nm}}, {cmg, ?ANGLE}];
msg_info(fdxVMG) ->
    [{vmg, {int, 0.01, 2, kn}}];
msg_info(fdxTrueWind) ->
    [{tws, {int, 0.01, 2, 'm/s'}}, {twa, ?ANGLE}];
msg_info(fdxVariation) ->
    [{var, ?ANGLE}];
msg_info(fdxTargetBoatSpeed) ->
    [{tbs, {int, 0.01, 2, kn}}];
msg_info(fdxWaypointETA) ->
    [{wcv, {int, 0.01, 2, kn}}, {ttg, duration}];
msg_info(fdxPosition) ->
    [{lat, {float, deg}}, {lon, {float, deg}}, {f1, undefined}, {f2, undefined}];
msg_info(fdxSogCog) ->
    [{sog, {int, 0.01, 2, kn}}, {cog, ?ANGLE}];
msg_info(fdxWaypoint) ->
    [{btw, ?ANGLE}, {cts, ?ANGLE}, {dtw, {int, 0.001, 3, nm}}];
msg_info(fdxXTE) ->
    [{x, undefined}, {xte, {int, 0.001, 3, nm}}];
msg_info(fdxTime) ->
    [{time, time_of_day}, {date, date}, {x, undefined}];
msg_info(fdxCurrent) ->
    [{set, ?ANGLE}, {drift, {int, 0.01, 2, kn}}];
msg_info(fdxRouteLeg) ->
    [{from, undefined}, {to, undefined}];
msg_info(unknown) ->
    [{id, undefined}, {data, undefined}].

binxor(Bin) ->
    binxor(Bin, 0).

binxor(<<H, T/binary>>, Xor) ->
    binxor(T, H bxor Xor);
binxor(<<>>, Xor) ->
    Xor.

%% Returns Angle, or 'Unknown' if the message's magnitude is 'Unknown'.
angle_if('Unknown', _Angle) -> 'Unknown';
angle_if(_Magnitude, Angle) -> Angle.

chk_exception_int(MaxVal, Val) ->
    if
        Val == MaxVal ->
            'Unknown';
        true ->
            Val
    end.

-spec fmt_msg({Time :: non_neg_integer(), msg()}) -> iodata().
fmt_msg({Time, {MsgName, Vals}}) ->
    Fs =
        try
            [
                fmt_field(Name, TypeInfo, Val)
             || {{Name, TypeInfo}, Val} <- lists:zip(msg_info(MsgName), Vals)
            ]
        catch
            _:_X:S ->
                io:format("**ERROR: ~p\n~p\n", [_X, S]),
                [io_lib:format("** VALUES: ~p", [Vals])]
        end,
    [
        fmt_ms_time(Time),
        io_lib:format(
            " ~w:",
            [MsgName]
        ),
        string:join(Fs, "; "),
        $\n
    ].

%% Formats a timestamp in milliseconds.  Times less than one day are
%% treated as time of day (or relative time), and formatted as
%% HH:MM:SS.mmm; larger times are treated as absolute (since epoch),
%% and formatted as YYYY-MM-DD HH:MM:SS.mmm (UTC).  `undefined' (no
%% time known yet) is formatted as "--:--:--.---".
fmt_ms_time(undefined) ->
    "--:--:--.---";
fmt_ms_time(Milliseconds) when Milliseconds >= 86400000 ->
    {{Y, Mo, D}, _} =
        calendar:system_time_to_universal_time(Milliseconds, millisecond),
    [
        io_lib:format("~w-~2.2.0w-~2.2.0w ", [Y, Mo, D]),
        fmt_tod(Milliseconds)
    ];
fmt_ms_time(Milliseconds) ->
    fmt_tod(Milliseconds).

fmt_tod(Milliseconds) ->
    Ms = Milliseconds rem 1000,
    R0 = Milliseconds div 1000,
    Sec = R0 rem 60,
    R1 = R0 div 60,
    Min = R1 rem 60,
    R2 = R1 div 60,
    Hr = R2 rem 24,
    io_lib:format(
        "~2.2.0w:~2.2.0w:~2.2.0w.~3.3.0w",
        [Hr, Min, Sec, Ms]
    ).

fmt_field(Name, TypeInfo, Val) ->
    [atom_to_list(Name), " = ", fmt_val(TypeInfo, Val)].

fmt_val(_TypeInfo, Val) when is_atom(Val) ->
    atom_to_list(Val);
fmt_val(TypeInfo, Val) ->
    case TypeInfo of
        {int, Resolution, Decimals, Units} ->
            if
                Decimals /= undefined, Decimals > 0 ->
                    [
                        io_lib:format("~.*f", [Decimals, Val * Resolution]),
                        fmt_units(Units)
                    ];
                Decimals /= undefined, Decimals < 0 ->
                    [
                        io_lib:format("~p", [Val * Resolution]),
                        fmt_units(Units)
                    ];
                true ->
                    [io_lib:format("~p", [Val]), fmt_units(Units)]
            end;
        duration ->
            io_lib:format(
                "~w:~2.2.0w:~2.2.0w",
                [Val div 3600, (Val div 60) rem 60, Val rem 60]
            );
        date ->
            {Y, Mo, D} = Val,
            io_lib:format("~w-~2.2.0w-~2.2.0w", [Y, Mo, D]);
        time_of_day ->
            io_lib:format(
                "~2.2.0w:~2.2.0w:~2.2.0w",
                [Val div 3600, (Val div 60) rem 60, Val rem 60]
            );
        {float, Units} ->
            [io_lib:format("~.5f", [Val]), fmt_units(Units)];
        _ ->
            io_lib:format("~w", [Val])
    end.

fmt_units(undefined) ->
    "";
fmt_units(Units) ->
    [$\s | atom_to_list(Units)].

-ifdef(TEST).
-include_lib("eunit/include/eunit.hrl").

basic_test() ->
    ?assertEqual(
        {ok, {fdxApparentWind, [0, 0]}, <<>>},
        decode(<<01, 04, 05, 0, 0, 0, 0, 0, 16#81>>)
    ).

sync_test() ->
    {error, {bad_framing, <<6, 9>>}, Rest} =
        decode(<<06, 09, 16#81, 01, 04, 05, 0, 0, 0, 0, 0, 16#81>>),
    ?assertEqual(
        {ok, {fdxApparentWind, [0, 0]}, <<>>},
        decode(Rest)
    ).

%% Builds a valid frame for Id and Data.
frame(Id, Data) ->
    <<Id, (byte_size(Data)), (Id bxor byte_size(Data)), Data/binary, (binxor(Data)), ?END>>.

dec(Id, Data) ->
    {ok, Msg, <<>>} = decode(frame(Id, Data)),
    Msg.

date_test() ->
    ?assertMatch(
        {fdxTime, [_, {2020, 5, 30}, 2]},
        dec(16#24, <<10, 0, 0, 30, 5, 28, 2>>)
    ),
    ?assertMatch(
        {fdxTime, ['Unknown', 'Unknown', 2]},
        dec(16#24, <<16#ff, 16#ff, 16#ff, 16#ff, 16#ff, 16#ff, 2>>)
    ),
    %% GPS default before fix
    ?assertMatch(
        {fdxTime, [_, 'Unknown', 2]},
        dec(16#24, <<10, 0, 0, 31, 12, 253, 2>>)
    ).

angle_test() ->
    %% 0xffff is a valid angle
    ?assertEqual(
        {fdxHeading, [16#ffff, 16#81]},
        dec(16#02, <<16#ff, 16#ff, 16#81>>)
    ),
    ?assertEqual(
        {fdxSogCog, [100, 16#ffff]},
        dec(16#21, <<100, 0, 16#ff, 16#ff>>)
    ),
    %% ... but unknown when the magnitude is
    ?assertEqual(
        {fdxSogCog, ['Unknown', 'Unknown']},
        dec(16#21, <<16#ff, 16#ff, 0, 1>>)
    ),
    ?assertEqual(
        {fdxTrueWind, ['Unknown', 'Unknown']},
        dec(16#12, <<16#ff, 16#ff, 0, 1>>)
    ),
    ?assertEqual(
        {fdxCurrent, ['Unknown', 'Unknown']},
        dec(16#25, <<0, 1, 16#ff, 16#ff>>)
    ),
    ?assertEqual(
        {fdxMadeGood, ['Unknown', 'Unknown']},
        dec(16#10, <<16#ff, 16#ff, 0, 1>>)
    ).

no_data_test() ->
    ?assertEqual(
        {fdxLog, ['Unknown']},
        dec(16#04, <<16#ff, 16#ff, 16#ff>>)
    ),
    ?assertEqual(
        {fdxPosition, ['Unknown', 'Unknown', 0, 16#ff]},
        dec(16#20, <<16#ff, 0, 0, 16#ff, 0, 0, 0, 16#ff>>)
    ).

checksum_test() ->
    ?assertMatch(
        {error, {bad_data_checksum, _}, <<>>},
        decode(<<01, 04, 05, 0, 0, 0, 1, 0, 16#81>>)
    ).

-endif.
