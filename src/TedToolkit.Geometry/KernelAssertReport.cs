// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts AssertReport, ReportSpec and AssertArray in solidcore/src/geom/assert_array.rs.

using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>Identifies an object check and supplies the optional measurements and names for its diagnostic.</summary>
public sealed record KernelAssertReportSpec
{
    /// <summary>The object that executed the check.</summary>
    public ulong? Reporter { get; init; }
    /// <summary>The reporting class's native type code.</summary>
    public long ReportingType { get; init; }
    /// <summary>The label table selected by the reporting class.</summary>
    public ulong ListIndex { get; init; }
    /// <summary>The position of the check in the selected table.</summary>
    public ulong TestIndex { get; init; }
    /// <summary>The object being checked.</summary>
    public ulong? Owner { get; init; }
    /// <summary>The native type of the object being checked.</summary>
    public long OwnerType { get; init; }
    /// <summary>The supplied type name of the checked object.</summary>
    public string? OwnerTypeName { get; init; }
    /// <summary>The optional second object in a pair check.</summary>
    public ulong? Other { get; init; }
    /// <summary>The native type of the second object.</summary>
    public long OtherType { get; init; }
    /// <summary>The supplied type name of the second object.</summary>
    public string? OtherTypeName { get; init; }
    /// <summary>The check's tolerance, or <see cref="KernelAssertReport.Undefined"/>.</summary>
    public double Tolerance { get; init; } = KernelAssertReport.Undefined;
    /// <summary>The measured value, or <see cref="KernelAssertReport.Undefined"/>.</summary>
    public double Value { get; init; } = KernelAssertReport.Undefined;
    /// <summary>An optional replacement for the label message. Empty text selects the label message.</summary>
    public string? Message { get; init; }
}

/// <summary>A labelled kernel validation report. Equality follows check identity and ignores displayed measurements.</summary>
public sealed class KernelAssertReport : IEquatable<KernelAssertReport>
{
    /// <summary>The native sentinel for an unset measurement or parameter coordinate.</summary>
    public const double Undefined = 1.23456e-61;

    /// <summary>Creates the failed check from the reporting class's label table.</summary>
    public KernelAssertReport(KernelAssertReportSpec spec) : this(spec, GetLabels(spec)) { }

    /// <summary>Creates a report using a caller-supplied label table, including labels for optional checks.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The check index is outside the supplied table.</exception>
    public KernelAssertReport(KernelAssertReportSpec spec, ReadOnlySpan<KernelAssertLabel> labels)
    {
        ArgumentNullException.ThrowIfNull(spec);
        if (spec.TestIndex >= (ulong)labels.Length)
            throw new ArgumentOutOfRangeException(nameof(spec), "The test index is past the end of the assert label list.");
        Spec = spec;
        var label = labels[(int)spec.TestIndex];
        Category = label.Category;
        Name = label.Name;
        Message = string.IsNullOrEmpty(spec.Message) ? label.Message : spec.Message;
        MessageForFile = label.MessageForFile;
        Value = spec.Value;
    }

    /// <summary>The supplied reporting context.</summary>
    public KernelAssertReportSpec Spec { get; }
    /// <summary>Whether the check passed. New reports default to a failed check.</summary>
    public bool Passed { get; init; }
    /// <summary>The group of checks this label belongs to.</summary>
    public KernelAssertCategory Category { get; }
    /// <summary>The short label of the check.</summary>
    public string Name { get; }
    /// <summary>The label message or the caller's replacement.</summary>
    public string? Message { get; }
    /// <summary>The label's optional message without measurements.</summary>
    public string? MessageForFile { get; }
    /// <summary>The current measurement.</summary>
    public double Value { get; set; }
    /// <summary>The parameter on the owner, or an undefined pair when absent.</summary>
    public Point2d OwnerParameter { get; set; } = new(Undefined, Undefined);
    /// <summary>The parameter on the second object, or an undefined pair when absent.</summary>
    public Point2d OtherParameter { get; set; } = new(Undefined, Undefined);
    /// <summary>The measured spatial separation, or <see cref="Undefined"/>.</summary>
    public double Distance { get; set; } = Undefined;
    /// <summary>Whether this label reports a warning while leaving the parent check valid.</summary>
    public bool IsWarning => KernelAssertLabels.IsWarning(Spec.ReportingType, Spec.ListIndex, Spec.TestIndex);

    /// <summary>Formats the message with its defined measurements in the native log format.</summary>
    public string FormatLogMessage()
    {
        var message = Message ?? "?";
        var tolerance = Spec.Tolerance;
        if (Value == Undefined)
            return tolerance == Undefined ? message : $"{message} (tolerance={FormatNumber(tolerance)})";
        return tolerance == Undefined ? $"{message} (offset={FormatNumber(Value)})"
            : $"{message} (offset={FormatNumber(Value)}, tolerance={FormatNumber(tolerance)})";
    }

    private static ReadOnlySpan<KernelAssertLabel> GetLabels(KernelAssertReportSpec spec)
    {
        ArgumentNullException.ThrowIfNull(spec);
        return KernelAssertLabels.Get(spec.ReportingType, spec.ListIndex).AsSpan();
    }

    // printf %6.8lg: general format has at least two exponent digits, a lowercase
    // exponent and a six-character minimum width, including signed zero and NaN.
    private static string FormatNumber(double value)
    {
        var text = double.IsNaN(value) ? (double.IsNegative(value) ? "-nan" : "nan")
            : double.IsPositiveInfinity(value) ? "inf" : double.IsNegativeInfinity(value) ? "-inf"
            : value.ToString("g8", CultureInfo.InvariantCulture);
        return text.PadLeft(6);
    }

    /// <summary>Compares class, list, check, category, pass flag and both subject objects.</summary>
    public bool Equals(KernelAssertReport? other) => other is not null &&
        Spec.ReportingType == other.Spec.ReportingType && Spec.ListIndex == other.Spec.ListIndex &&
        Spec.TestIndex == other.Spec.TestIndex && Category == other.Category && Passed == other.Passed &&
        Spec.Owner == other.Spec.Owner && Spec.Other == other.Spec.Other;

    /// <summary>Compares two reports by check identity.</summary>
    public static bool operator ==(KernelAssertReport? left, KernelAssertReport? right) => Equals(left, right);
    /// <summary>Tests whether two reports have distinct check identities.</summary>
    public static bool operator !=(KernelAssertReport? left, KernelAssertReport? right) => !Equals(left, right);

    /// <inheritdoc/>
    public override bool Equals(object? obj) => obj is KernelAssertReport report && Equals(report);
    /// <inheritdoc/>
    public override int GetHashCode() => HashCode.Combine(Spec.ReportingType, Spec.ListIndex, Spec.TestIndex,
        Category, Passed, Spec.Owner, Spec.Other);
}

/// <summary>Validation reports in insertion order, with one entry per check identity.</summary>
public sealed class KernelAssertReportSet
{
    private readonly List<KernelAssertReport> _reports = [];
    private readonly HashSet<KernelAssertReport> _identities = [];

    /// <summary>Creates an empty report set.</summary>
    public KernelAssertReportSet() => Reports = _reports.AsReadOnly();
    /// <summary>A read-only view of the reports in insertion order.</summary>
    public IReadOnlyList<KernelAssertReport> Reports { get; }
    /// <summary>Whether the most recent add succeeded. A caller may also set this flag explicitly.</summary>
    public bool LastAdd { get; set; }
    /// <summary>Tests check identity independently of its reporter and measurements.</summary>
    public bool Contains(KernelAssertReport report) => _identities.Contains(report);
    /// <summary>Appends the report when its check identity is new and updates <see cref="LastAdd"/>.</summary>
    public bool Add(KernelAssertReport report)
    {
        ArgumentNullException.ThrowIfNull(report);
        LastAdd = _identities.Add(report);
        if (LastAdd)
            _reports.Add(report);
        return LastAdd;
    }

    /// <summary>Finds the first matching reporter, check, class and subject objects, or returns null.</summary>
    public int? Find(ulong? reporter, ulong testIndex, long reportingType, ulong? owner, ulong? other)
    {
        var index = _reports.FindIndex(r => r.Spec.Reporter == reporter && r.Spec.TestIndex == testIndex &&
            r.Spec.ReportingType == reportingType && r.Spec.Owner == owner && r.Spec.Other == other);
        return index >= 0 ? index : null;
    }

    /// <summary>Returns the report at the supplied index, or null outside the set.</summary>
    public KernelAssertReport? Get(int index) => (uint)index < (uint)_reports.Count ? _reports[index] : null;

    /// <summary>Removes the indexed report and returns it, or returns null outside the set.</summary>
    public KernelAssertReport? RemoveAt(int index)
    {
        if (Get(index) is not { } report)
            return null;
        _reports.RemoveAt(index);
        _identities.Remove(report);
        return report;
    }
}
