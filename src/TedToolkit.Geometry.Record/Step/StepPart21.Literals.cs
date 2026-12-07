using System.Globalization;
using System.Text;

namespace TedToolkit.Geometry.Record.Step;

public static partial class StepPart21
{
    private sealed partial class Parser
    {
        private string ReadText()
        {
            var start = _position;
            StringBuilder? raw = null;
            var lookahead = new TextLookahead();
            while (!AtEnd)
            {
                var current = Current;
                if (current is not ('\'' or '\r' or '\n'))
                {
                    _position++;
                    continue;
                }
                var chunk = text.AsSpan(start, _position - start);
                _position++;
                if (current == '\'' && Current != '\'')
                {
                    if (MayEndText(_position, ref lookahead))
                        return DecodeText(raw is null ? chunk.ToString() : raw.Append(chunk).ToString());
                    // Some writers leave an apostrophe undoubled inside a parameter (#21177).
                    continue;
                }
                raw ??= new StringBuilder();
                raw.Append(chunk);
                if (current == '\'')
                {
                    raw.Append('\'');
                    _position++;
                }
                start = _position;
            }
            throw Syntax("Unterminated string.");
        }

        private bool MayEndText(int position, ref TextLookahead lookahead)
        {
            var start = position;
            while (position < text.Length)
            {
                if (text[position] is ' ' or '\t' or '\r' or '\n' or '\f')
                {
                    position++;
                    continue;
                }
                if (!text.AsSpan(position).StartsWith("/*", StringComparison.Ordinal))
                    break;

                // A later apostrophe within this comment-shaped text can reuse the close and
                // any verified trivia suffix instead of searching the same text again.
                var close = position >= lookahead.CommentStart && position + 2 <= lookahead.CommentEnd
                    ? lookahead.CommentEnd
                    : text.IndexOf("*/", position + 2, StringComparison.Ordinal);
                if (close < 0)
                    return true; // Normal trivia parsing will report the unterminated comment.
                lookahead.CommentStart = position;
                lookahead.CommentEnd = close;
                position = close + 2;
                if (close >= lookahead.TriviaStart && position <= lookahead.TriviaEnd)
                    position = lookahead.TriviaEnd;
            }
            if (position > lookahead.TriviaEnd)
            {
                lookahead.TriviaStart = start;
                lookahead.TriviaEnd = position;
            }
            return position == text.Length || text[position] is ',' or ')';
        }

        private struct TextLookahead
        {
            internal int CommentStart;
            internal int CommentEnd;
            internal int TriviaStart;
            internal int TriviaEnd;
        }

        private void SkipQuotedText()
        {
            while (!AtEnd)
            {
                if (text[_position++] != '\'')
                    continue;
                if (Current != '\'')
                    return;
                _position++;
            }
            throw Syntax("Unterminated string.");
        }

        private string ReadToDelimiter(char delimiter)
        {
            var start = _position;
            SkipToDelimiter(delimiter);
            return text[start..(_position - 1)];
        }

        private void SkipToDelimiter(char delimiter)
        {
            var end = text.IndexOf(delimiter, _position);
            if (end < 0)
            {
                _position = text.Length;
                throw Syntax($"Unterminated value. Expected '{delimiter}'.");
            }
            _position = end + 1;
        }

        private static string DecodeText(string raw)
        {
            var firstEscape = raw.IndexOf('\\');
            if (firstEscape < 0)
                return raw;

            var decoded = new StringBuilder(raw.Length).Append(raw.AsSpan(0, firstEscape));
            var runEnd = -1;
            var i = firstEscape;
            while (i < raw.Length)
            {
                var rest = raw.AsSpan(i);
                if (rest.StartsWith(@"\\", StringComparison.Ordinal))
                {
                    decoded.Append('\\');
                    i += 2;
                }
                else if (rest.Length >= 5 && rest.StartsWith(@"\X\", StringComparison.Ordinal) &&
                    TryHex(rest.Slice(3, 2), out var byteValue))
                {
                    decoded.Append((char)byteValue);
                    i += 5;
                }
                else if (TryDecodeRun(raw, i, ref runEnd, decoded))
                {
                    i = runEnd + 4;
                }
                else if (rest.Length >= 4 && rest.StartsWith(@"\S\", StringComparison.Ordinal) && rest[3] is >= ' ' and <= '~')
                {
                    decoded.Append((char)(rest[3] + 128));
                    i += 4;
                }
                else
                {
                    decoded.Append(raw[i++]);
                }

                var next = raw.IndexOf('\\', i);
                if (next < 0)
                    next = raw.Length;
                decoded.Append(raw.AsSpan(i, next - i));
                i = next;
            }
            return decoded.ToString();
        }

        private static bool TryDecodeRun(string raw, int start, ref int runEnd, StringBuilder decoded)
        {
            var rest = raw.AsSpan(start);
            var width = rest.StartsWith(@"\X2\", StringComparison.Ordinal) ? 4 :
                rest.StartsWith(@"\X4\", StringComparison.Ordinal) ? 8 : 0;
            if (width == 0)
                return false;
            // Cache the next terminator, including the result of a search to the end of the string.
            if (runEnd < start)
            {
                runEnd = raw.IndexOf(@"\X0\", start + 1, StringComparison.Ordinal);
                if (runEnd < 0)
                    runEnd = raw.Length;
            }
            if (runEnd == raw.Length)
                return false;

            var hex = raw.AsSpan(start + 4, Math.Max(0, runEnd - start - 4));
            char high = '\0';
            for (var i = 0; i < hex.Length; i += width)
            {
                if (!TryHex(hex.Slice(i, Math.Min(width, hex.Length - i)), out var value))
                    continue;
                if (width == 8)
                    decoded.Append(Rune.TryCreate((int)value, out var scalar) ? scalar.ToString() : "?");
                else
                    AppendCodeUnit(decoded, (char)value, ref high);
            }
            if (high != '\0')
                decoded.Append('\uFFFD');
            return true;
        }

        private static void AppendCodeUnit(StringBuilder decoded, char unit, ref char high)
        {
            if (high != '\0')
            {
                if (char.IsLowSurrogate(unit))
                {
                    decoded.Append(high).Append(unit);
                    high = '\0';
                    return;
                }
                decoded.Append('\uFFFD');
                high = '\0';
            }
            if (char.IsHighSurrogate(unit))
                high = unit;
            else
                decoded.Append(char.IsLowSurrogate(unit) ? '\uFFFD' : unit);
        }

        private static bool TryHex(ReadOnlySpan<char> span, out uint value) =>
            uint.TryParse(span, NumberStyles.AllowHexSpecifier, CultureInfo.InvariantCulture, out value);

        private static string ExpandShortName(string name) => name switch
        {
            "A2PL3D" => "AXIS2_PLACEMENT_3D",
            "ADVFC" => "ADVANCED_FACE",
            "BSCWK" => "B_SPLINE_CURVE_WITH_KNOTS",
            "BSSWK" => "B_SPLINE_SURFACE_WITH_KNOTS",
            "CLSSHL" => "CLOSED_SHELL",
            "CMCRSG" => "COMPOSITE_CURVE_SEGMENT",
            "CMPCRV" => "COMPOSITE_CURVE",
            "CNBSUN" => "CONVERSION_BASED_UNIT",
            "CRTPNT" => "CARTESIAN_POINT",
            "DMNEXP" => "DIMENSIONAL_EXPONENTS",
            "DRCTN" => "DIRECTION",
            "EDGCRV" => "EDGE_CURVE",
            "EDGLP" => "EDGE_LOOP",
            "FBSR" => "FACETED_BREP_SHAPE_REPRESENTATION",
            "FCBND" => "FACE_BOUND",
            "FCOTBN" => "FACE_OUTER_BOUND",
            "FCSRF" => "FACE_SURFACE",
            "FCTBR" => "FACETED_BREP",
            "GMRPCN" => "GEOMETRIC_REPRESENTATION_CONTEXT",
            "GMTST" => "GEOMETRIC_SET",
            "LMWU" => "LENGTH_MEASURE_WITH_UNIT",
            "LNGUNT" => "LENGTH_UNIT",
            "MNSLBR" => "MANIFOLD_SOLID_BREP",
            "NMDUNT" => "NAMED_UNIT",
            "ORNEDG" => "ORIENTED_EDGE",
            "PAMWU" => "PLANE_ANGLE_MEASURE_WITH_UNIT",
            "PLYLP" => "POLY_LOOP",
            "PRDCT" => "PRODUCT",
            "PRDDFN" => "PRODUCT_DEFINITION",
            "PRDFSH" => "PRODUCT_DEFINITION_SHAPE",
            "SHDFRP" => "SHAPE_DEFINITION_REPRESENTATION",
            "SHPRPR" => "SHAPE_REPRESENTATION",
            "SHRPRL" => "SHAPE_REPRESENTATION_RELATIONSHIP",
            "TRMCRV" => "TRIMMED_CURVE",
            "UMWU" => "UNCERTAINTY_MEASURE_WITH_UNIT",
            "VRTPNT" => "VERTEX_POINT",
            _ => name,
        };
    }
}
