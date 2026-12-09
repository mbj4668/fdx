%%% Implementation of the `fdx` command line tool.
%%%
%%% Reads 'binary' (e.g., 'nxb') and 'dump' files, and converts to
%%% 'csv' or pretty text.
-module(fdx_script).

-export([main/1]).

-define(CNT_PDUS, 1).
-define(CNT_ERRORS, 2).
-define(CNT_SIZE, 2).

main(Args) ->
    io:setopts([{encoding, unicode}]),
    eclip:parse(Args, spec(), #{}).

spec() ->
    #{
        require_cmd => true,
        cmds =>
            [
                cmd_convert()
            ]
    }.

cmd_convert() ->
    #{
        cmd => "convert",
        help =>
            {doc, [
                {p,
                    "Convert or pretty print INFILE with FDX data"
                    " to some other format."},
                {dl, "Supported input formats are:", [
                    {"binary", "Raw binary data from FDX, e.g., 'nxb' files"},
                    {"dump", "fdxread's dump format"}
                ]},
                {p,
                    "By default, the input format is guessed from the input"
                    " file contents."},
                {dl, "Supported output formats are:", [
                    {"pretty", "Human readable"},
                    {"csv", "TBD"},
                    {"errors", "Print errors"}
                ]}
            ]},
        opts => [
            #{short => $q, long => "quiet", type => flag},
            #{
                short => $F,
                long => "infmt",
                help => "Format of INFILE",
                type => {enum, [binary, dump]}
            },
            #{
                short => $f,
                long => "outfmt",
                type => {enum, [csv, pretty, errors]},
                default => pretty
            },
            #{
                short => $P,
                long => "pretty-strings",
                type => flag,
                help => "Try to detect strings in binary data"
            },
            #{short => $o, name => outfile, type => file},
            #{
                long => "date",
                metavar => "YYYY-MM-DD",
                type => {custom, fun parse_date/1},
                help =>
                    "UTC date when binary INFILE starts; used if the"
                    " data has GPS time but no date"
            }
        ],
        args => [#{name => infname, metavar => "INFILE", type => file}],
        cb => fun do_convert/9
    }.

do_convert(Env, CmdStack, Quiet, InFmt0, OutFmt, PStr, OutFName, Date, InFName) ->
    try
        InFmt =
            case InFmt0 of
                undefined ->
                    case guess_format(InFName) of
                        unknown ->
                            throw([InFName, ": unknown format"]);
                        InFmt1 ->
                            InFmt1
                    end;
                _ ->
                    InFmt0
            end,
        if
            OutFmt == csv ->
                throw("csv output is not yet implemented");
            true ->
                ok
        end,
        {CloseF, WriteF} =
            if
                OutFName /= undefined ->
                    {ok, OutFd} = file:open(OutFName, [write, raw, binary, delayed_write]),
                    {fun() -> file:close(OutFd) end, fun(Bin) -> file:write(OutFd, Bin) end};
                true ->
                    {fun() -> ok end, fun(Bin) -> io:put_chars(Bin) end}
            end,
        Cnts = counters:new(?CNT_SIZE, []),
        ErrorF =
            fun(Error) ->
                counters:add(Cnts, ?CNT_ERRORS, 1),
                io:format(standard_error, "** ~999p\n", [Error])
            end,
        {F, FInitState} =
            case OutFmt of
                pretty ->
                    {
                        fun
                            ({_Time, {error, _, _} = Error}, Acc) ->
                                counters:add(Cnts, ?CNT_PDUS, 1),
                                ErrorF(Error),
                                Acc;
                            (TPDU, Acc) ->
                                counters:add(Cnts, ?CNT_PDUS, 1),
                                WriteF(fdx:fmt_pdu(TPDU, PStr)),
                                Acc
                        end,
                        []
                    };
                errors ->
                    {
                        fun
                            ({_Time, {error, _, _} = Error}, Acc) ->
                                counters:add(Cnts, ?CNT_PDUS, 1),
                                ErrorF(Error),
                                Acc;
                            (_, Acc) ->
                                counters:add(Cnts, ?CNT_PDUS, 1),
                                Acc
                        end,
                        []
                    }
            end,
        try
            _FEndState =
                case InFmt of
                    binary ->
                        BinOpts =
                            case Date of
                                undefined -> #{};
                                _ -> #{date => Date}
                            end,
                        fdx_binary:read_binary_file(
                            InFName, F, FInitState, BinOpts
                        );
                    dump ->
                        fdx_dump:read_dump_file(InFName, F, FInitState)
                end,
            if
                (not Quiet) andalso (OutFmt == pretty orelse OutFmt == errors) ->
                    PDUs = counters:get(Cnts, ?CNT_PDUS),
                    if
                        PDUs > 0 ->
                            Errors = counters:get(Cnts, ?CNT_ERRORS),
                            io:format(
                                standard_error,
                                "Errors: ~w / ~.4f%\n",
                                [
                                    Errors,
                                    100 * Errors / PDUs
                                ]
                            );
                        true ->
                            ok
                    end;
                true ->
                    ok
            end
        after
            CloseF()
        end
    catch
        throw:Reason ->
            io:format(standard_error, "** Error: ~s\n\n", [Reason]),
            eclip:print_help(standard_io, Env, CmdStack),
            halt(1);
        _:terminated ->
            halt(1);
        _:_Error:StackTrace ->
            IsEpipe =
                case StackTrace of
                    [{_M, _F, _A, Extra} | _] ->
                        case lists:keysearch(error_info, 1, Extra) of
                            {value, {_, #{cause := {device, epipe}}}} ->
                                true;
                            _ ->
                                false
                        end;
                    _ ->
                        false
                end,
            if
                not IsEpipe ->
                    io:format(standard_error, "** ~p\n  ~p\n", [_Error, StackTrace]),
                    halt(1);
                true ->
                    halt(0)
            end
    end.

parse_date(Str) ->
    try
        [Y, M, D] = [list_to_integer(X) || X <- string:split(Str, "-", all)],
        true = calendar:valid_date(Y, M, D),
        {ok, {Y, M, D}}
    catch
        _:_ ->
            error
    end.

%% A dump file is a text file where the first non-comment line is
%% "<time> <len> <hex bytes...>".  Anything else is treated as binary.
guess_format(FName) ->
    {ok, Fd} = file:open(FName, [read, raw, binary, read_ahead]),
    try
        guess_format_fd(Fd)
    after
        file:close(Fd)
    end.

guess_format_fd(Fd) ->
    case file:read_line(Fd) of
        {ok, <<$#, _/binary>>} ->
            guess_format_fd(Fd);
        {ok, Line} ->
            try fdx_dump:decode_dump(Line) of
                _ -> dump
            catch
                _:_ -> binary
            end;
        eof ->
            throw("empty input file");
        {error, _} ->
            binary
    end.
