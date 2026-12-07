// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts metric tolerance classes from solidcore/src/threads/metric.rs.

namespace TedToolkit.Geometry;

/// <summary>A metric thread tolerance class with one position and separate pitch and crest diameter grades.</summary>
public readonly record struct MetricThreadToleranceClass
{
    private static readonly MetricThreadToleranceClass[] StandardClasses =
    [
        new(IsoMetricThreadPosition.InternalH, 4, 4), new(IsoMetricThreadPosition.InternalG, 5, 5), new(IsoMetricThreadPosition.InternalH, 5, 5),
        new(IsoMetricThreadPosition.InternalG, 6, 6), new(IsoMetricThreadPosition.InternalH, 6, 6), new(IsoMetricThreadPosition.InternalG, 7, 7),
        new(IsoMetricThreadPosition.InternalH, 7, 7), new(IsoMetricThreadPosition.InternalG, 8, 8), new(IsoMetricThreadPosition.InternalH, 8, 8),
        new(IsoMetricThreadPosition.ExternalH, 3, 4), new(IsoMetricThreadPosition.ExternalG, 4, 4), new(IsoMetricThreadPosition.ExternalH, 4, 4),
        new(IsoMetricThreadPosition.ExternalG, 5, 4), new(IsoMetricThreadPosition.ExternalG, 5, 6), new(IsoMetricThreadPosition.ExternalH, 5, 4),
        new(IsoMetricThreadPosition.ExternalH, 5, 6), new(IsoMetricThreadPosition.ExternalE, 6, 6), new(IsoMetricThreadPosition.ExternalF, 6, 6),
        new(IsoMetricThreadPosition.ExternalG, 6, 6), new(IsoMetricThreadPosition.ExternalH, 6, 6), new(IsoMetricThreadPosition.ExternalE, 7, 6),
        new(IsoMetricThreadPosition.ExternalG, 7, 6), new(IsoMetricThreadPosition.ExternalH, 7, 6), new(IsoMetricThreadPosition.ExternalE, 8, 8),
        new(IsoMetricThreadPosition.ExternalG, 8, 8), new(IsoMetricThreadPosition.ExternalE, 9, 8), new(IsoMetricThreadPosition.ExternalG, 9, 8),
        new(IsoMetricThreadPosition.ExternalH, 4, 6), new(IsoMetricThreadPosition.InternalH, 4, 6), new(IsoMetricThreadPosition.InternalH, 4, 5),
    ];

    /// <summary>The classes recommended by ISO 965-3.</summary>
    public static ReadOnlySpan<MetricThreadToleranceClass> Recommended => StandardClasses.AsSpan(0, 27);

    /// <summary>The MJ classes for external threads and the two internal diameter ranges.</summary>
    public static ReadOnlySpan<MetricThreadToleranceClass> MjClasses => StandardClasses.AsSpan(27);

    /// <summary>The recommended ISO classes followed by the MJ classes.</summary>
    public static ReadOnlySpan<MetricThreadToleranceClass> All => StandardClasses;

    /// <summary>The common tolerance position for both diameters.</summary>
    public IsoMetricThreadPosition Position { get; }

    /// <summary>The pitch diameter tolerance grade.</summary>
    public int PitchGrade { get; }

    /// <summary>The internal minor or external major diameter tolerance grade.</summary>
    public int CrestGrade { get; }

    /// <summary>The side to which this tolerance class applies.</summary>
    public ThreadSide Side => IsoMetricThreadTolerance.GetSide(Position);

    /// <summary>Creates a tolerance class for a position and the two diameter grades.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The position or a grade is unrecognized for the applicable side and diameter.</exception>
    public MetricThreadToleranceClass(IsoMetricThreadPosition position, int pitchGrade, int crestGrade)
    {
        var side = IsoMetricThreadTolerance.GetSide(position);
        if (!IsoMetricThreadTolerance.HasGrade(side, isCrest: false, pitchGrade))
            throw new ArgumentOutOfRangeException(nameof(pitchGrade), pitchGrade, "The pitch grade is not defined for this thread side.");
        if (!IsoMetricThreadTolerance.HasGrade(side, isCrest: true, crestGrade))
            throw new ArgumentOutOfRangeException(nameof(crestGrade), crestGrade, "The crest grade is not defined for this thread side.");
        Position = position;
        PitchGrade = pitchGrade;
        CrestGrade = crestGrade;
    }

    /// <summary>Parses an ISO class such as <c>6H</c> or <c>5g6g</c>. Uppercase letters designate internal threads.</summary>
    public static bool TryParse(ReadOnlySpan<char> text, out MetricThreadToleranceClass toleranceClass)
    {
        toleranceClass = default;
        var name = text.Trim();
        if (name.Length is not (2 or 4) || (name.Length == 4 && name[1] != name[3]))
            return false;

        var position = name[1] switch
        {
            'G' => IsoMetricThreadPosition.InternalG,
            'H' => IsoMetricThreadPosition.InternalH,
            'e' => IsoMetricThreadPosition.ExternalE,
            'f' => IsoMetricThreadPosition.ExternalF,
            'g' => IsoMetricThreadPosition.ExternalG,
            'h' => IsoMetricThreadPosition.ExternalH,
            _ => (IsoMetricThreadPosition?)null,
        };
        if (position is not { } validPosition)
            return false;

        var side = IsoMetricThreadTolerance.GetSide(validPosition);
        var pitchGrade = name[0] - '0';
        var crestGrade = name.Length == 4 ? name[2] - '0' : pitchGrade;
        if (!IsoMetricThreadTolerance.HasGrade(side, isCrest: false, pitchGrade) || !IsoMetricThreadTolerance.HasGrade(side, isCrest: true, crestGrade))
            return false;
        toleranceClass = new(validPosition, pitchGrade, crestGrade);
        return true;
    }

    /// <summary>Formats the class with the pitch grade first and omits a duplicate crest grade.</summary>
    public override string ToString()
    {
        if (PitchGrade == 0)
            return string.Empty;
        var letter = Position switch
        {
            IsoMetricThreadPosition.InternalG => 'G',
            IsoMetricThreadPosition.InternalH => 'H',
            IsoMetricThreadPosition.ExternalE => 'e',
            IsoMetricThreadPosition.ExternalF => 'f',
            IsoMetricThreadPosition.ExternalG => 'g',
            _ => 'h',
        };
        var pitch = (char)('0' + PitchGrade);
        return PitchGrade == CrestGrade ? $"{pitch}{letter}" : $"{pitch}{letter}{(char)('0' + CrestGrade)}{letter}";
    }
}
