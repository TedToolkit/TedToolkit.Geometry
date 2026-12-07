// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/step/protocol.rs.

using System.Collections.Immutable;
using System.Globalization;
using System.Text;

namespace TedToolkit.Geometry.Record.Step;

/// <summary>The application protocol identified by a Part 21 schema declaration.</summary>
public enum StepApplicationProtocol
{
    /// <summary>No supported protocol name was identified.</summary>
    Unknown,
    /// <summary>Configuration controlled design.</summary>
    Ap203 = 203,
    /// <summary>Automotive design.</summary>
    Ap214 = 214,
    /// <summary>Managed model-based 3D engineering.</summary>
    Ap242 = 242,
}

/// <summary>An edition of STEP AP242.</summary>
public enum StepAp242Edition
{
    /// <summary>Edition 1.</summary>
    First = 1,
    /// <summary>Edition 2.</summary>
    Second = 2,
    /// <summary>Edition 3.</summary>
    Third = 3,
    /// <summary>Edition 4.</summary>
    Fourth = 4,
}

/// <summary>The application protocol declared by a Part 21 file.</summary>
/// <param name="Protocol">The protocol identified by the first recognized schema name.</param>
/// <param name="Edition">The AP242 edition, when identified by the object identifier.</param>
/// <param name="Warning">An informational message when the declaration is missing or incomplete.</param>
public readonly record struct StepProtocolDeclaration(StepApplicationProtocol Protocol, StepAp242Edition? Edition, string? Warning)
{
    private const string Ap242Name = "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF";
    private const int MaximumSchemaNames = 16;
    private const int MaximumIdentifierArcs = 16;
    private const int MaximumShownScalars = 80;

    /// <summary>Formats the protocol and its edition for display.</summary>
    /// <returns>A display name for the declaration.</returns>
    public override string ToString() => Protocol switch
    {
        StepApplicationProtocol.Ap203 => "AP203",
        StepApplicationProtocol.Ap214 => "AP214",
        StepApplicationProtocol.Ap242 when Edition is { } edition => FormattableString.Invariant($"AP242 edition {(int)edition}"),
        StepApplicationProtocol.Ap242 => "AP242",
        _ => "an unknown protocol",
    };

    internal static StepProtocolDeclaration Read(ImmutableArray<string> schemas)
    {
        if (schemas.IsDefaultOrEmpty)
            return new(StepApplicationProtocol.Unknown, null, "the file declares no schema; it is read as far as it goes");
        for (var i = 0; i < Math.Min(schemas.Length, MaximumSchemaNames); i++)
        {
            var schema = schemas[i].AsSpan();
            var open = schema.IndexOf('{');
            var name = (open < 0 ? schema : schema[..open]).Trim();
            if (!Ascii.IsValid(name))
                continue;
            if (name.Equals(Ap242Name, StringComparison.OrdinalIgnoreCase))
            {
                if (open < 0)
                    return new(StepApplicationProtocol.Ap242, null, "the file declares AP242 without its edition; it is read as AP242");
                var rest = schema[(open + 1)..];
                var close = rest.IndexOf('}');
                var identifier = (close < 0 ? rest : rest[..close]).Trim();
                if (close >= 0 && ReadEdition(identifier) is { } edition)
                    return new(StepApplicationProtocol.Ap242, edition, null);
                return new(StepApplicationProtocol.Ap242, null, $"the file declares AP242 with the identifier {{ {Shown(identifier)} }}, which names no edition known here; it is read as AP242");
            }
            if (name.Equals("CONFIG_CONTROL_DESIGN", StringComparison.OrdinalIgnoreCase) ||
                name.Equals("AP203_CONFIGURATION_CONTROLLED_3D_DESIGN_OF_MECHANICAL_PARTS_AND_ASSEMBLIES_MIM_LF", StringComparison.OrdinalIgnoreCase) ||
                name.Equals("CONFIGURATION_CONTROL_3D_DESIGN_MIM_LF", StringComparison.OrdinalIgnoreCase))
                return new(StepApplicationProtocol.Ap203, null, null);
            if (name.Equals("AUTOMOTIVE_DESIGN", StringComparison.OrdinalIgnoreCase) ||
                name.Equals("AUTOMOTIVE_DESIGN_CC2", StringComparison.OrdinalIgnoreCase))
                return new(StepApplicationProtocol.Ap214, null, null);
        }
        var first = schemas[0].AsSpan().Trim();
        var warning = first.IsEmpty ? "the file declares no schema; it is read as far as it goes" :
            $"the file's schema {Shown(first)} is not AP203, AP214 or AP242; it is read as far as it goes";
        return new(StepApplicationProtocol.Unknown, null, warning);
    }

    private static StepAp242Edition? ReadEdition(ReadOnlySpan<char> identifier)
    {
        Span<uint> arcs = stackalloc uint[MaximumIdentifierArcs];
        var count = 0;
        foreach (var range in identifier.SplitAny(" \t\n\f\r"))
        {
            var token = identifier[range];
            if (token.IsEmpty)
                continue;
            if (token[0] == '+')
                token = token[1..];
            if (count == arcs.Length || token.IsEmpty || token.IndexOfAnyExceptInRange('0', '9') >= 0 ||
                !uint.TryParse(token, NumberStyles.None, CultureInfo.InvariantCulture, out arcs[count]))
                return null;
            count++;
        }
        return arcs[..count] switch
        {
            [1, 0, 10303, 442, 1, 1, 4] => StepAp242Edition.First,
            [1, 0, 10303, 442, 3, 1, 4] => StepAp242Edition.Second,
            [1, 0, 10303, 442, 4, 1, 4] => StepAp242Edition.Third,
            [1, 0, 10303, 442, 5 or 7, 1, 4] => StepAp242Edition.Fourth,
            _ => null,
        };
    }

    private static string Shown(ReadOnlySpan<char> text)
    {
        var scalars = 0;
        var length = 0;
        foreach (var rune in text.EnumerateRunes())
        {
            if (scalars++ == MaximumShownScalars)
                return string.Concat(text[..length], "…");
            length += rune.Utf16SequenceLength;
        }
        return text.ToString();
    }
}
