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
-export([fmt_msg/2, fmt_ms_time/1]).
-export([decode/1]).

-export_type([msg/0, msg_info/0, field_type/0]).

-type msg() :: {MsgName :: atom(), [FieldValue :: term()]}.
-type msg_info() :: [{FieldName :: atom(), field_type()}].
-type field_type() ::
    %% int => FieldVaule :: integer()
    {int, Resolution :: number, Decimals :: integer(), Unit :: atom()}
    %% float => FieldVaule :: float()
    | {float, Resolution :: number, Decimals :: integer(), Unit :: atom()}
    %% time_of_day => FieldVaule :: integer() | 'Unknown'
    | time_of_day
    %% date => FieldVaule :: {YYYY,MM,DD} | 'Unknown'
    | date
    | undefined.

-define(END, 16#81).

%% Decodes the first frame in Bin.
%% Returns {Msg, Rest}, where Msg is {error, Reason, Bytes} if the frame
%% could not be decoded, or need_more if Bin doesn't hold a complete frame.
-spec decode(Bin :: binary()) ->
    {msg() | {error, bad_data_checksum | bad_framing, binary()}, binary()}
    | need_more.
decode(<<?END, Rest/binary>>) ->
    %% stray end marker (e.g., at the start of a stream); skip it
    decode(Rest);
decode(<<Id, Len, Chk0, Rest/binary>> = Buf) when Chk0 == (Id bxor Len) ->
    case Rest of
        <<Data:Len/binary, Chk1, ?END, T/binary>> ->
            case binxor(Data) of
                Chk1 ->
                    {decode_msg(Id, Data), T};
                _Else ->
                    {{error, bad_data_checksum, <<Id, Len, Chk0, Data/binary, Chk1>>}, T}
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
            {{error, bad_framing, Garbage}, Rest};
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
%%
%% Frame rates below are from a typical log (Hz, approximate).
decode_msg(16#00, <<BSP:16/little>>) ->
    %% 2 Hz.  Boat speed through water, 0.01 kn.
    {fdxBoatSpeed, [BSP]};
decode_msg(16#01, <<AWS:16/little, AWA:16/little-signed>>) ->
    %% 4 Hz.  AWS: unit 0.01 m/s (0xffff = no data).
    %% AWA: signed, negative = port.
    {fdxApparentWind, [chk_exception_int(16#ffff, AWS), AWA]};
decode_msg(16#02, <<HDG:16/little, X>>) ->
    %% 5 Hz.  Heading (the csv's HDC).  X is always 0x81 (sic!).
    {fdxHeading, [HDG, X]};
decode_msg(16#04, <<Log:24/little>>) ->
    %% 1 Hz.  Total log, 0.01 nm.
    {fdxLog, [Log]};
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
decode_msg(16#10, <<DMG:16/little, CMG:16/little>>) ->
    %% 1 Hz.  Distance made good (0.01 nm) and course made good.
    {fdxMadeGood, [DMG, CMG]};
decode_msg(16#11, <<VMG:16/little-signed>>) ->
    %% 1.3 Hz.  VMG (to wind), 0.01 kn.
    {fdxVMG, [chk_exception_int(-16#8000, VMG)]};
decode_msg(16#12, <<TWS:16/little, TWA:16/little-signed>>) ->
    %% 4 Hz.  True wind.
    {fdxTrueWind, [chk_exception_int(16#ffff, TWS), TWA]};
decode_msg(16#13, <<Var:16/little-signed>>) ->
    %% 0.25 Hz.  Magnetic variation.
    {fdxVariation, [Var]};
decode_msg(16#14, <<TBS:16/little>>) ->
    %% Target boat speed, 0.01 kn (0xffff = no data).
    {fdxTargetBoatSpeed, [chk_exception_int(16#ffff, TBS)]};
decode_msg(16#17, <<WCV:16/little-signed, H, M, S>>) ->
    %% 0.5 Hz.  Waypoint closing velocity (0.01 kn), and time to
    %% waypoint.  No data: 0080ffffff.
    {fdxWaypointETA, [
        chk_exception_int(-16#8000, WCV),
        chk_exception_int(16#ffffff, (H bsl 16) bor (M bsl 8) bor S)
    ]};
decode_msg(16#20, <<LatDeg, LatMin:16/little, LonDeg, LonMin:16/little, F1, F2>>) ->
    %% 2 Hz.  GPS position.  Degrees + 0.001 minutes.
    %% F1 is 0xe0 (sometimes 0xe1, 0xe8) with fix, 0x00 without.
    %% F2 is 0x00 or 0xff.  FIXME: hemisphere bits not known (all data
    %% is N/E).
    {fdxPosition, [LatDeg + LatMin / 60000, LonDeg + LonMin / 60000, F1, F2]};
decode_msg(16#21, <<SOG:16/little, COG:16/little>>) ->
    %% 1 Hz.  GPS SOG (0.01 kn) and COG.  ffffffff = no data.
    {fdxSogCog, [chk_exception_int(16#ffff, SOG), chk_exception_int(16#ffff, COG)]};
decode_msg(16#22, <<BTW:16/little, CTS:16/little, DTW:24/little>>) ->
    %% 0.5 Hz.  Bearing and distance to waypoint (DTW in 0.001 nm), and
    %% course to steer.  ffffffffffffff = no data.
    {fdxWaypoint, [
        chk_exception_int(16#ffff, BTW),
        chk_exception_int(16#ffff, CTS),
        chk_exception_int(16#ffffff, DTW)
    ]};
decode_msg(16#23, <<X:16/little, XTE:24/little-signed>>) ->
    %% 0.5 Hz.  Cross track error, 0.001 nm.  X is always 0xffff.
    %% No data: ffff000080.
    {fdxXTE, [X, chk_exception_int(-16#800000, XTE)]};
decode_msg(16#24, <<H, M, S, Day, Month, Year, X>>) ->
    %% 1 Hz.  GPS time (UTC) and date.  Day, Month, Year are 0xff if
    %% not known.  Year is years since 1998 (0x1c = 28 was seen on
    %% 2026-05-30).  The Nexus Race csv DATE column is days since
    %% 1998-04-27 (10260 = 2026-05-30).  X is always 2.
    %% Without GPS fix, all of H, M, S, Day, Month, Year are 0xff, but
    %% the message is still sent every second.
    Time =
        if
            H < 24, M < 60, S < 60 -> H * 3600 + M * 60 + S;
            true -> 'Unknown'
        end,
    Date =
        if
            Year == 16#ff; Month == 16#ff; Day == 16#ff -> 'Unknown';
            true -> {1998 + Year, Month, Day}
        end,
    {fdxTime, [Time, Date, X]};
decode_msg(16#25, <<Set:16/little, Drift:16/little>>) ->
    %% 0.5 Hz.  Current: set and drift (0.01 kn).  ffffffff = no data.
    {fdxCurrent, [chk_exception_int(16#ffff, Set), chk_exception_int(16#ffff, Drift)]};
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
    [{temp, {int, 1, undefined, 'C'}}];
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
    [{wcv, {int, 0.01, 2, kn}}, {ttg, hms}];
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

chk_exception_int(MaxVal, Val) ->
    if
        Val == MaxVal ->
            'Unknown';
        true ->
            Val
    end.

-spec fmt_msg({Time :: non_neg_integer(), msg()}, boolean()) -> iodata().
fmt_msg({Time, {MsgName, Vals}}, Pretty) ->
    Fs =
        try
            Infos = msg_info(MsgName),
            %% Fields is used for type infos that refer to other fields
            Fields = lists:zip([Name || {Name, _} <- Infos], Vals),
            [
                fmt_field(Name, TypeInfo, Val, Fields, Pretty)
             || {{Name, TypeInfo}, Val} <- lists:zip(Infos, Vals)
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

fmt_field(Name, TypeInfo, Val, Fields, Pretty) ->
    [atom_to_list(Name), " = ", fmt_val(TypeInfo, Val, Fields, Pretty)].

fmt_val(_TypeInfo, Val, _Fields, _) when is_atom(Val) ->
    atom_to_list(Val);
fmt_val(TypeInfo, Val, Fields, Pretty) ->
    case TypeInfo of
        {int, Resolution, Decimals, Units} ->
            case Units of
                'K' when Decimals == 2 ->
                    ValC = Val - 27315,
                    [
                        io_lib:format("~.*f", [Decimals, ValC * Resolution]),
                        " C"
                    ];
                'Pa' when Decimals == -2 ->
                    ValBar = Val / 1000,
                    [
                        io_lib:format("~.3f", [ValBar]),
                        " bar"
                    ];
                rad ->
                    io_lib:format(
                        "~.1f deg",
                        [Val * Resolution * 180 / math:pi()]
                    );
                'rad/s' ->
                    io_lib:format(
                        "~.1f deg/s",
                        [Val * Resolution * 180 / math:pi()]
                    );
                _ when Decimals /= undefined, Decimals > 0 ->
                    [
                        io_lib:format("~.*f", [Decimals, Val * Resolution]),
                        fmt_units(Units)
                    ];
                _ when Decimals /= undefined, Decimals < 0 ->
                    [
                        io_lib:format("~p", [Val * Resolution]),
                        fmt_units(Units)
                    ];
                _ ->
                    [io_lib:format("~p", [Val]), fmt_units(Units)]
            end;
        hms ->
            <<H, M, S>> = <<Val:24>>,
            io_lib:format("~w:~2.2.0w:~2.2.0w", [H, M, S]);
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
        {enums, Enums} ->
            case lists:keyfind(Val, 2, Enums) of
                {Str, _} ->
                    Str;
                _ ->
                    integer_to_list(Val)
            end;
        {enums, OtherFieldId, Enums} ->
            case proplists:get_value(OtherFieldId, Fields) of
                undefined ->
                    integer_to_list(Val);
                OtherVal ->
                    case lists:keyfind({OtherVal, Val}, 2, Enums) of
                        {Str, _} ->
                            Str;
                        _ ->
                            integer_to_list(Val)
                    end
            end;
        {bits, _Bits} ->
            %% FIXME: NYI.  loop over all bits and see which ones are set
            %% in Val.
            integer_to_list(Val);
        _ when is_binary(Val), Pretty ->
            ValL = binary_to_list(Val),
            case printable_list(ValL) of
                true ->
                    [$", ValL, $"];
                false when Pretty ->
                    pr(Val)
            end;
        _ ->
            io_lib:format("~w", [Val])
    end.

printable_list(L) ->
    lists:all(fun(Ch) -> Ch >= 32 end, L) andalso io_lib:printable_list(L).

fmt_units(undefined) ->
    "";
fmt_units(Units) ->
    [$\s | atom_to_list(Units)].

-define(is_pr(Ch),
    ((Ch) == 32 orelse
        ((Ch) >= 48 andalso (Ch) =< 57) orelse
        ((Ch) >= 65 andalso (Ch) =< 122))
).
-define(tr(Ch),
    if
        (Ch) == 32 -> $.;
        true -> Ch
    end
).

pr(<<>>) ->
    "<<>>";
pr(Bin) ->
    ["<<", pr0(Bin), ">>"].

pr0(<<A, B, C, Rest/binary>>) when ?is_pr(A), ?is_pr(B), ?is_pr(C) ->
    [$", ?tr(A), ?tr(B), ?tr(C) | pr1(Rest)];
pr0(<<A>>) ->
    [integer_to_list(A)];
pr0(<<A, Rest/binary>>) ->
    [integer_to_list(A), $, | pr0(Rest)].

pr1(<<A>>) when ?is_pr(A) ->
    [?tr(A), $"];
pr1(<<A, Rest/binary>>) when ?is_pr(A) ->
    [?tr(A) | pr1(Rest)];
pr1(Bin) ->
    [$", $, | pr0(Bin)].

-ifdef(TEST).
-include_lib("eunit/include/eunit.hrl").

basic_test() ->
    ?assertEqual(
        {{fdxApparentWind, [0, 0]}, <<>>},
        decode(<<01, 04, 05, 0, 0, 0, 0, 0, 16#81>>)
    ).

sync_test() ->
    {{error, bad_framing, <<6, 9>>}, Rest} =
        decode(<<06, 09, 16#81, 01, 04, 05, 0, 0, 0, 0, 0, 16#81>>),
    ?assertEqual(
        {{fdxApparentWind, [0, 0]}, <<>>},
        decode(Rest)
    ).

checksum_test() ->
    ?assertMatch(
        {{error, bad_data_checksum, _}, <<>>},
        decode(<<01, 04, 05, 0, 0, 0, 1, 0, 16#81>>)
    ).

-endif.
