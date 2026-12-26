%%% Decoder for raw binary FDX data, e.g., Nexus Race 'nxb' files, or
%%% data read directly from the serial line.
%%%
%%% The data is a stream of FDX frames, each ending with 0x81.  The
%%% stream itself has no timestamps, so each message is timestamped with
%%% the time from the most recent fdxTime (0x24) message:
%%%
%%%   - If the date is known (from the fdxTime message itself, or from the
%%%     `date` option), the time is milliseconds since the epoch (UTC).
%%%     The `date` option is the UTC date when the data starts; the
%%%     date is advanced by one day when the time of day wraps past
%%%     midnight.  A date in an fdxTime message always takes precedence.
%%%   - Otherwise the time is milliseconds since midnight (UTC).
%%%   - Messages before the first fdxTime message with a valid time get the time
%%%     `undefined`.
%%%
%%% fdxTime messages are sent at a fixed rate, slightly slower than 1 Hz;
%%% with GPS fix a second is skipped now and then.  The period differs
%%% between setups (1.008 s and 1.024 s have been seen).  Without GPS
%%% fix, fdxTime messages are still sent, but with unknown time.  The time
%%% is then estimated by adding the average message period, as measured
%%% while the time was known (or 1 s if no measurement), per fdxTime
%%% message to the last time, until the GPS time is known again.
-module(fdx_binary).

-export([read_binary_file/1, read_binary_file/3, read_binary_file/4]).

-export_type([time/0, opts/0]).

-include_lib("kernel/include/file.hrl").

-type time() :: non_neg_integer() | undefined.
-type opts() :: #{date => calendar:date()}.

-record(ts, {
    %% calendar:date() | undefined
    date,
    %% time of day in milliseconds of the latest fdxTime message (known or
    %% estimated), or undefined
    tod,
    %% current timestamp, see time()
    time,
    %% true if `tod` is a time from the GPS (i.e., not estimated)
    tod_known = false,
    %% for measuring the fdxTime message period: number of seconds
    %% elapsed over `period_n` consecutive fdxTime messages with known time
    period_secs = 0,
    period_n = 0
}).

-define(GREGORIAN_EPOCH_SECS, 62167219200).
-define(DAY_MS, 86400000).
%% A time of day decrease larger than this (in milliseconds) means that we
%% passed midnight (as opposed to, e.g., a small GPS time glitch).
-define(MIDNIGHT_WRAP, 12 * 3600 * 1000).

-spec read_binary_file(FileName :: string()) ->
    [{time(), fdx:msg()}].
read_binary_file(FName) ->
    lists:reverse(
        read_binary_file(FName, fun(TMsg, Acc) -> [TMsg | Acc] end, [])
    ).

-spec read_binary_file(
    FileName :: string(),
    fun(({time(), fdx:msg()}, Acc0 :: term()) -> Acc1 :: term()),
    InitAcc :: term()
) ->
    Acc :: term().
read_binary_file(FName, F, InitAcc) ->
    read_binary_file(FName, F, InitAcc, #{}).

-spec read_binary_file(
    FileName :: string(),
    fun(({time(), fdx:msg()}, Acc0 :: term()) -> Acc1 :: term()),
    InitAcc :: term(),
    opts()
) ->
    Acc :: term().
read_binary_file(FName, F, InitAcc, Opts) ->
    ZOpts =
        case lists:suffix(".gz", FName) of
            true -> [compressed];
            false -> []
        end,
    %% A read waits until it has got all the bytes asked for (or eof).
    %% That's fine for a regular file, where we use read_ahead and big
    %% reads for speed.  But for a device (e.g., the GND-10's serial
    %% port) a 1024 byte read would wait for ~3 s of FDX data, and
    %% read_ahead for minutes, so there we read byte by byte, and
    %% messages are delivered as soon as they are received.
    {ROpts, ReadSize} =
        case file:read_file_info(FName) of
            {ok, #file_info{type = regular}} ->
                {[read_ahead], 1024};
            {ok, #file_info{type = device}} ->
                set_raw_tty(FName),
                {[], 1};
            _ ->
                {[], 1}
        end,
    {ok, Fd} = file:open(FName, [read, raw, binary] ++ ROpts ++ ZOpts),
    TS = #ts{date = maps:get(date, Opts, undefined)},
    try
        read_binary_fd(Fd, ReadSize, F, InitAcc, <<>>, TS)
    after
        file:close(Fd)
    end.

%% Puts a serial port in raw mode, so that the FDX bytes are passed
%% through untouched; by default the tty driver treats the data as typed
%% text: e.g., reads wait for a newline, 0x04 means end of file, and
%% 0x03, 0x11, 0x13, 0x7f... are removed.  Echo is turned off as well, so
%% that the received data isn't sent back.  Erlang can't set terminal
%% modes itself, so we run stty (with the device as stdin, which works on
%% both Linux and BSD/macOS).  Errors are ignored, since the device may
%% not be a tty at all.
set_raw_tty(Dev) ->
    case os:find_executable("sh") of
        false ->
            ok;
        Sh ->
            Port = open_port(
                {spawn_executable, Sh},
                [
                    {args, ["-c", "stty raw -echo < \"$1\" 2>/dev/null", "sh", Dev]},
                    exit_status,
                    stderr_to_stdout
                ]
            ),
            wait_port_exit(Port)
    end.

wait_port_exit(Port) ->
    receive
        {Port, {data, _}} -> wait_port_exit(Port);
        {Port, {exit_status, _}} -> ok
    end.

read_binary_fd(Fd, ReadSize, F, Acc, Buf, TS) ->
    case file:read(Fd, ReadSize) of
        {ok, Data} ->
            {Buf1, Acc1, TS1} =
                decode_buf(<<Buf/binary, Data/binary>>, F, Acc, TS),
            read_binary_fd(Fd, ReadSize, F, Acc1, Buf1, TS1);
        eof ->
            Acc
    end.

decode_buf(Buf, F, Acc, TS) ->
    case fdx:decode(Buf) of
        {ok, Msg, Rest} ->
            TS1 = update_time(Msg, TS),
            decode_buf(Rest, F, F({TS1#ts.time, Msg}, Acc), TS1);
        {error, Error, Rest} ->
            decode_buf(Rest, F, F({TS#ts.time, {error, Error}}, Acc), TS);
        need_more ->
            {Buf, Acc, TS}
    end.

update_time({fdxTime, [MsgTime, MsgDate0, _X]}, #ts{date = Date0, tod = PrevTod} = TS0) ->
    TS = measure_period(MsgTime, TS0),
    Known = is_integer(MsgTime),
    Period = period_ms(TS),
    {Tod0, Date1} =
        case MsgTime of
            T when is_integer(T) ->
                {T * 1000, Date0};
            _ when PrevTod == undefined ->
                {undefined, Date0};
            _ when PrevTod + Period >= ?DAY_MS ->
                %% estimated time passed midnight
                {PrevTod + Period - ?DAY_MS, maybe_next_day(Date0)};
            _ ->
                {PrevTod + Period, Date0}
        end,
    Date =
        case MsgDate0 of
            {_, _, _} = MsgDate ->
                MsgDate;
            _ when Date1 == Date0,
                   Tod0 /= undefined,
                   PrevTod /= undefined,
                   Tod0 < PrevTod - ?MIDNIGHT_WRAP ->
                maybe_next_day(Date1);
            _ ->
                Date1
        end,
    Time =
        if
            Tod0 == undefined ->
                undefined;
            Date == undefined ->
                Tod0;
            true ->
                (calendar:datetime_to_gregorian_seconds({Date, {0, 0, 0}}) -
                    ?GREGORIAN_EPOCH_SECS) * 1000 + Tod0
        end,
    TS#ts{date = Date, tod = Tod0, time = Time, tod_known = Known};
update_time(_, TS) ->
    TS.

%% Measure the fdxTime message period over consecutive messages with known
%% time.  Only steps of 1 or 2 seconds are counted (a skipped second
%% gives a step of 2); anything else is a glitch or a gap in the data.
measure_period(MsgTime, #ts{tod_known = true, tod = PrevTod} = TS) ->
    case MsgTime of
        T when is_integer(T) ->
            case (T - PrevTod div 1000 + 86400) rem 86400 of
                Step when Step == 1; Step == 2 ->
                    TS#ts{
                        period_secs = TS#ts.period_secs + Step,
                        period_n = TS#ts.period_n + 1
                    };
                _ ->
                    TS
            end;
        _ ->
            TS
    end;
measure_period(_, TS) ->
    TS.

period_ms(#ts{period_n = 0}) ->
    1000;
period_ms(#ts{period_secs = Secs, period_n = N}) ->
    round(Secs * 1000 / N).

maybe_next_day(undefined) ->
    undefined;
maybe_next_day(Date) ->
    next_day(Date).

next_day(Date) ->
    calendar:gregorian_days_to_date(calendar:date_to_gregorian_days(Date) + 1).

-ifdef(TEST).
-include_lib("eunit/include/eunit.hrl").

tmsg(H, M, S, Date) ->
    {fdxTime, [H * 3600 + M * 60 + S, Date, 2]}.

time_test() ->
    T0 = #ts{},
    %% no date => time of day
    #ts{time = 3600000} = update_time(tmsg(1, 0, 0, 'Unknown'), T0),
    %% date from message
    #ts{time = Abs} = update_time(tmsg(8, 16, 28, {2026, 5, 30}), T0),
    ?assertEqual(
        {{2026, 5, 30}, {8, 16, 28}},
        calendar:system_time_to_universal_time(Abs, millisecond)
    ),
    %% date from option, wraps past midnight
    T1 = update_time(tmsg(23, 59, 59, 'Unknown'), #ts{date = {2026, 9, 17}}),
    #ts{date = {2026, 9, 18}, time = Abs2} =
        update_time(tmsg(0, 0, 1, 'Unknown'), T1),
    ?assertEqual(
        {{2026, 9, 18}, {0, 0, 1}},
        calendar:system_time_to_universal_time(Abs2, millisecond)
    ),
    %% small backwards step does not advance the date
    #ts{date = {2026, 9, 17}} = update_time(tmsg(23, 59, 58, 'Unknown'), T1),
    %% unknown time before any known time
    #ts{time = undefined} = update_time(tmsg2('Unknown'), T0),
    %% unknown time => estimated, also past midnight
    T2 = update_time(tmsg2('Unknown'), T1),
    #ts{date = {2026, 9, 18}, tod = 0} = T2,
    #ts{date = {2026, 9, 18}, tod = 1000} = update_time(tmsg2('Unknown'), T2),
    %% back to known time
    #ts{date = {2026, 9, 18}, tod = 60000} =
        update_time(tmsg(0, 1, 0, 'Unknown'), T2).

period_test() ->
    %% 3 steps of 1 s and one of 2 s => 1.25 s period
    TS = lists:foldl(
        fun(Sec, Acc) -> update_time(tmsg(10, 0, Sec, 'Unknown'), Acc) end,
        #ts{},
        [0, 1, 2, 4, 5]
    ),
    #ts{period_secs = 5, period_n = 4} = TS,
    #ts{tod = Tod} = update_time(tmsg2('Unknown'), TS),
    ?assertEqual(10 * 3600000 + 5000 + 1250, Tod).

tmsg2(Time) ->
    {fdxTime, [Time, 'Unknown', 2]}.

read_binary_file_test() ->
    %% garbage, a time message (01:00:00, no date), a frame with a bad
    %% data checksum, and a good frame
    Data =
        <<6, 9, 16#81,
          16#24, 7, 16#23, 1, 0, 0, 16#ff, 16#ff, 16#ff, 2, 16#fc, 16#81,
          1, 4, 5, 0, 0, 0, 1, 0, 16#81,
          1, 4, 5, 0, 0, 0, 0, 0, 16#81>>,
    FName = filename:join(
        os:getenv("TMPDIR", "/tmp"),
        "fdx_binary_test." ++ os:getpid()
    ),
    ok = file:write_file(FName, Data),
    try
        ?assertEqual(
            [
                {undefined, {error, {bad_framing, <<6, 9>>}}},
                {3600000, {fdxTime, [3600, 'Unknown', 2]}},
                {3600000, {error, {bad_data_checksum, <<1, 4, 5, 0, 0, 0, 1, 0>>}}},
                {3600000, {fdxApparentWind, [0, 0]}}
            ],
            read_binary_file(FName)
        )
    after
        file:delete(FName)
    end.

-endif.
