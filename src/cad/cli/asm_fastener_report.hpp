// asm_fastener_report.hpp — the text that reports an assembly's fastener checks: one line per
// fastener statement in the shape `cad check` uses, then the count line. Nothing here loads, places or
// checks anything; the answers come in as the FastenerCheckError check_fastener (T-355) returned.
//
//     ok   e.asm:5:3: fastener "ISO 4762 M5x12" "s1" into base.mount[1].bore
//     FAIL e.asm:6:5: fastener "ISO 7089 5" "w1" into lid.stock.top: needs a round face
//     3 fasteners checked, 1 failed
//
// The rules, exactly:
//   1. fastener_text is `fastener "<designation>" "<name>" into <INST>.<face>` — the statement as it is
//      written, with one space between its parts. INST is instances[f.instance].name, or "?" when
//      f.instance is not below instances.size(), so nothing reads past the end.
//   2. fastener_fail_reason by error value: none -> ""; bad_instance -> INST + " has no part";
//      no_face -> INST + " has no face " + f.face; not_round -> "needs a round face"; any other value
//      -> "fails".
//   3. fastener_line is "ok   " (two letters, three spaces) when the error is none, else "FAIL " (one
//      space); then name + ":" + line + ":" + column + ": " with the line and column of the fastener's
//      statement; then fastener_text; then, only when the error is not none, ": " and
//      fastener_fail_reason; then '\n'.
//   4. fasteners_report is the EMPTY string when there are no fasteners — no count line. Otherwise the
//      fastener_line of each fastener in order, for the fasteners whose error is not none or for every
//      fastener when `all` is true, then the count line: N + " fastener checked, " + K + " failed\n"
//      when N == 1, else N + " fasteners checked, " + K + " failed\n", with N = fasteners.size() and K
//      the number of fasteners whose error is not none.
//
// Why:
//   - The same line shape as a mate's (D-037): `ok` / `FAIL`, the place an editor can jump to, the
//     statement, a short reason — one report, one way to read it.
//   - The reasons for a missing part and a missing face are worded exactly as a mate's are, so the same
//     breakage reads the same whichever statement meets it.
//   - No fasteners, no text at all: an assembly without fasteners must print exactly what it printed
//     before fasteners were checked.
//   - Only failing lines unless `all`: the report of a healthy assembly is its count lines.
//
// Cost: O(fasteners) plus the length of the text it returns. Thread safety: reads only its arguments
// and allocates what it returns, so concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <span>, <string>, <string_view>, cad/lang/ast.hpp, cad/model/asm_fastener_check.hpp,
// cad/model/asm_fasteners.hpp and cad/model/asm_instances.hpp.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>

#include "cad/lang/ast.hpp"
#include "cad/model/asm_fastener_check.hpp"
#include "cad/model/asm_fasteners.hpp"
#include "cad/model/asm_instances.hpp"

namespace cad::cli {

namespace detail {

// The name of instances[index], or "?" when index is not below instances.size() so no caller reads out
// of range.
inline std::string_view fastener_instance_name(std::span<const cad::model::InstanceRecord> instances,
                                               std::size_t index)
{
    if (index >= instances.size())
        return "?";
    return instances[index].name;
}

} // namespace detail

// The fastener as a user writes it: fastener "<designation>" "<name>" into <INST>.<face>. Inputs: the
// record and the instance list the record's index refers to; an index past the end prints "?". Returns
// the text with no newline.
inline std::string fastener_text(const cad::model::FastenerRecord& f,
                                 std::span<const cad::model::InstanceRecord> instances)
{
    std::string out = "fastener \"";
    out += f.designation;
    out += "\" \"";
    out += f.name;
    out += "\" into ";
    out += detail::fastener_instance_name(instances, f.instance);
    out += '.';
    out += f.face;
    return out;
}

// Why the fastener's check did not hold, in the table at the top of this file: "" when e is none,
// "fails" for an e outside the enum. Inputs: the record, the instance list, the error from
// check_fastener. Returns the reason with no newline and no leading space.
inline std::string fastener_fail_reason(const cad::model::FastenerRecord& f,
                                        std::span<const cad::model::InstanceRecord> instances,
                                        cad::model::FastenerCheckError e)
{
    switch (e) {
    case cad::model::FastenerCheckError::none:
        return std::string();
    case cad::model::FastenerCheckError::bad_instance:
        return std::string(detail::fastener_instance_name(instances, f.instance)) + " has no part";
    case cad::model::FastenerCheckError::no_face:
        return std::string(detail::fastener_instance_name(instances, f.instance)) + " has no face " +
               f.face;
    case cad::model::FastenerCheckError::not_round:
        return "needs a round face";
    }
    return "fails";
}

// One line with its '\n': "ok   " when e is none, else "FAIL " followed by the reason; then
// name + ":" + line + ":" + column + ": " from the fastener's own statement in tree, then
// fastener_text. Inputs: the tree the fastener was parsed from, the file name to print, the record,
// the instance list, the error. Requires: tree.statements holds f.stmt.
inline std::string fastener_line(const cad::lang::SyntaxTree& tree, std::string_view name,
                                 const cad::model::FastenerRecord& f,
                                 std::span<const cad::model::InstanceRecord> instances,
                                 cad::model::FastenerCheckError e)
{
    const bool ok = (e == cad::model::FastenerCheckError::none);
    const auto& stmt = tree.statements[static_cast<std::size_t>(f.stmt)];
    std::string out = ok ? "ok   " : "FAIL ";
    out += name;
    out += ':';
    out += std::to_string(stmt.line);
    out += ':';
    out += std::to_string(stmt.column);
    out += ": ";
    out += fastener_text(f, instances);
    if (!ok) {
        out += ": ";
        out += fastener_fail_reason(f, instances, e);
    }
    out += '\n';
    return out;
}

// The whole report: the line of every fastener that failed, plus the line of every fastener when `all`
// is true, in the order of fasteners, then the count line described at the top of this file. Inputs:
// the tree, the file name, the records, the instance list, errors[i] as the answer for fasteners[i].
// Returns the empty string when there are no fasteners.
//
// Requires: errors.size() == fasteners.size() (not checked).
inline std::string fasteners_report(const cad::lang::SyntaxTree& tree, std::string_view name,
                                    std::span<const cad::model::FastenerRecord> fasteners,
                                    std::span<const cad::model::InstanceRecord> instances,
                                    std::span<const cad::model::FastenerCheckError> errors, bool all)
{
    if (fasteners.empty())
        return std::string();
    std::string out;
    std::size_t failed = 0;
    for (std::size_t i = 0; i < fasteners.size(); ++i) {
        const bool ok = (errors[i] == cad::model::FastenerCheckError::none);
        if (!ok)
            ++failed;
        if (all || !ok)
            out += fastener_line(tree, name, fasteners[i], instances, errors[i]);
    }
    out += std::to_string(fasteners.size());
    out += (fasteners.size() == 1) ? " fastener checked, " : " fasteners checked, ";
    out += std::to_string(failed);
    out += " failed\n";
    return out;
}

} // namespace cad::cli
