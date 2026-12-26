%%% Decoder for FDX dump format (as written by fdxread's dumpserial.py)
%%%
%%% Each line represents one serial read, not necessarily one complete
%%% frame.  A frame may be split over several lines, and one line may
%%% contain several frames.
%%%
%%% Format:
%%%   ss.ddd len b0 b1 ...
%%%
%%%     ss.ddd is time since epoch or relative time (time since the
%%%            previous line)
%%%     len    is the length of the data (in bytes or characters;
%%%            not used by this decoder)
%%%     b0-bN  is data in hex
%%%
%%%   Fields are separated by space or tab.  Lines starting with '#'
%%%   are comments.
-module(fdx_dump).

-export([read_dump_file/1, read_dump_file/3]).
-export([decode_dump/1]).

-export_type([line/0, time/0]).

-type line() :: binary().
%% Milliseconds; since epoch if the file has absolute timestamps,
%% otherwise since the start of the file.
-type time() :: non_neg_integer().

%% Timestamps less than this (in seconds) are treated as relative.
-define(MIN_ABS_TIME, 1000000000).

-spec read_dump_file(FileName :: string()) ->
    [{time(), fdx:msg()}].
read_dump_file(FName) ->
    lists:reverse(
        read_dump_file(FName, fun(TMsg, Acc) -> [TMsg | Acc] end, [])
    ).

-spec read_dump_file(
    FileName :: string(),
    fun(({time(), fdx:msg()}, Acc0 :: term()) -> Acc1 :: term()),
    InitAcc :: term()
) ->
    Acc :: term().
read_dump_file(FName, F, InitAcc) ->
    ZOpts =
        case lists:suffix(".gz", FName) of
            true -> [compressed];
            false -> []
        end,
    {ok, Fd} = file:open(FName, [read, raw, binary, read_ahead] ++ ZOpts),
    try
        read_dump_fd(Fd, F, InitAcc, <<>>, 0)
    after
        file:close(Fd)
    end.

read_dump_fd(Fd, F, Acc, Buf, PrevT) ->
    case file:read_line(Fd) of
        {ok, <<$#, _/binary>>} ->
            read_dump_fd(Fd, F, Acc, Buf, PrevT);
        {ok, Line} ->
            try decode_dump(Line) of
                {T0, Data} ->
                    T =
                        if
                            T0 < ?MIN_ABS_TIME * 1000 -> PrevT + T0;
                            true -> T0
                        end,
                    {Buf1, Acc1} =
                        decode_buf(<<Buf/binary, Data/binary>>, T, F, Acc),
                    read_dump_fd(Fd, F, Acc1, Buf1, T)
            catch
                _:_ ->
                    %% Bad or empty line; skip it
                    read_dump_fd(Fd, F, Acc, Buf, PrevT)
            end;
        _ ->
            Acc
    end.

decode_buf(Buf, T, F, Acc) ->
    case fdx:decode(Buf) of
        {ok, Msg, Rest} ->
            decode_buf(Rest, T, F, F({T, Msg}, Acc));
        {error, Error, Rest} ->
            decode_buf(Rest, T, F, F({T, {error, Error}}, Acc));
        need_more ->
            {Buf, Acc}
    end.

%% Decodes a single dump line into a timestamp in milliseconds (as
%% found in the line, i.e., absolute or relative) and the raw data.
-spec decode_dump(Line :: line()) -> {time(), binary()}.
decode_dump(Line) ->
    [TimeB, _LenB | HexBs] =
        binary:split(Line, [<<" ">>, <<"\t">>, <<"\r">>, <<"\n">>], [global, trim_all]),
    Data = binary:decode_hex(iolist_to_binary(HexBs)),
    {parse_time(TimeB), Data}.

parse_time(TimeB) ->
    case binary:split(TimeB, <<".">>) of
        [SecB, FracB] when FracB /= <<>> ->
            %% Use the first three decimals; pad if shorter
            <<MsB:3/binary, _/binary>> = <<FracB/binary, "000">>,
            binary_to_integer(SecB) * 1000 + binary_to_integer(MsB);
        [SecB | _] ->
            binary_to_integer(SecB) * 1000
    end.

-ifdef(TEST).
-include_lib("eunit/include/eunit.hrl").

decode_dump_test() ->
    ?assertEqual(
        {1471876733645, <<2, 3, 1, 16#0e, 16#26, 0, 16#28, 16#81>>},
        decode_dump(<<"1471876733.645\t24\t 02 03 01 0e 26 00 28 81\n">>)
    ),
    ?assertEqual(
        {29, <<1, 4, 5, 255, 255, 0, 0, 0, 16#81>>},
        decode_dump(<<"0.029944 9\t01 04 05 ff ff 00 00 00 81\n">>)
    ).

read_dump_file_test() ->
    %% garbage, a good frame split over two lines, and a frame with a
    %% bad data checksum
    Data =
        <<"# comment\n"
          "0.100 3 06 09 81\n"
          "0.100 4 01 04 05 00\n"
          "0.100 5 00 00 00 00 81\n"
          "0.100 9 01 04 05 00 00 00 01 00 81\n">>,
    FName = filename:join(
        os:getenv("TMPDIR", "/tmp"),
        "fdx_dump_test." ++ os:getpid()
    ),
    ok = file:write_file(FName, Data),
    try
        ?assertEqual(
            [
                %% at least 6 bytes are needed to detect bad framing, so
                %% it's reported when the second line is read
                {200, {error, {bad_framing, <<6, 9>>}}},
                {300, {fdxApparentWind, [0, 0]}},
                {400, {error, {bad_data_checksum, <<1, 4, 5, 0, 0, 0, 1, 0>>}}}
            ],
            read_dump_file(FName)
        )
    after
        file:delete(FName)
    end.

-endif.
