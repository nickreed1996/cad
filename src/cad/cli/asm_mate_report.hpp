// asm_mate_report.hpp — the text that reports an assembly's mates: one line per mate statement in the
// shape `cad check` uses, then the count line. Nothing here loads, places or checks anything; the
// answers come in as the MateCheck records check_mate (T-338) returned.
//
//     ok   enclosure.asm:6:3: concentric(base.mount[1].bore, lid.hole[1].bore)
//     FAIL enclosure.asm:7:3: coincident(lid.stock.bottom, base.stock.top): 0.5 mm apart
//     FAIL enclosure.asm:8:3: concentric(base.m.bore, lid.pin.side[1]): lid has no face pin.side[1]
//     3 mates checked, 2 failed
//
// The reasons a mate does not hold, one per MateCheckError:
//
//     check.error      result
//     none             "" (empty, whatever check.face holds)
//     bad_instance     <name of SIDE's instance> + " has no part"
//     no_face          <name of SIDE's instance> + " has no face " + SIDE.face
//     fails            by check.face.error:
//         apart          cad::check::size_text(check.face.gap) + " mm apart"
//         wrong_surface  "needs two round faces" for a concentric mate, else "needs two plane faces"
//         same_way       "the faces look the same way"
//         bad_tol        "bad tolerance"
//         bad_face       "bad face"
//         bad_transform  "bad placement"
//         none, or any other value   "fails"
//
// SIDE is mate.b when check.side == 2, else mate.a. check.face is read only when check.error is fails.
//
// Why:
//   - The lines have the shape of `cad check`'s report ("ok   " / "FAIL ") because a failing mate is a
//     finding about the design, like a failed manufacturing check; the place of the statement is added
//     so an editor can jump to it (D-037).
//   - Every mate is reported, not only the first failure: mates are independent statements and a
//     reviewer wants the whole list after a part changed.
//   - "<instance> has no face <name>" is the downstream impact SPEC §6.4 asks for: a part change that
//     renamed or removed a face.
//   - The gap is printed with six decimals at most because a mate can be off by a hair (the check
//     tolerance is 1e-6 mm) and "0 mm apart" on a failing line would be a lie.
//   - The mate is printed from the record, not copied from the source, so it is the same text however
//     the line was spaced.
//
// Cost: O(mates), each line O(its length). Thread safety: reads only its arguments and allocates what
// it returns, so concurrent calls on shared read-only inputs are safe.
//
// Only <cstddef>, <span>, <string>, <string_view>, cad/check/report.hpp, cad/lang/ast.hpp,
// cad/model/asm_instances.hpp, cad/model/asm_mate_check.hpp, cad/model/asm_mates.hpp and
// cad/ops/concentric_faces.hpp.
#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <string_view>

#include "cad/check/report.hpp"
#include "cad/lang/ast.hpp"
#include "cad/model/asm_instances.hpp"
#include "cad/model/asm_mate_check.hpp"
#include "cad/model/asm_mates.hpp"
#include "cad/ops/concentric_faces.hpp"

namespace cad::cli {

namespace detail {

// The name of instances[index], or "?" when index is past the end so no caller reads out of range.
inline std::string_view instance_name(std::span<const cad::model::InstanceRecord> instances,
                                      std::size_t index)
{
    if (index >= instances.size())
        return "?";
    return instances[index].name;
}

} // namespace detail

// The mate as a user writes it: KIND(A.face, B.face), where KIND is "concentric" for
// MateKind::concentric and "coincident" for any other kind, and each name is the side's instance name
// or "?" for a side whose instance index is past the end. No newline.
inline std::string mate_text(const cad::model::MateRecord& mate,
                             std::span<const cad::model::InstanceRecord> instances)
{
    std::string out = (mate.kind == cad::model::MateKind::concentric) ? "concentric" : "coincident";
    out += '(';
    out += detail::instance_name(instances, mate.a.instance);
    out += '.';
    out += mate.a.face;
    out += ", ";
    out += detail::instance_name(instances, mate.b.instance);
    out += '.';
    out += mate.b.face;
    out += ')';
    return out;
}

// Why the mate does not hold, in the table at the top of this file; "" when check.error is none, and
// "fails" for a check.face.error this file has no words for. SIDE is mate.b when check.side == 2, else
// mate.a; check.face is read only when check.error is fails. No newline.
inline std::string mate_reason(const cad::model::MateRecord& mate,
                               std::span<const cad::model::InstanceRecord> instances,
                               const cad::model::MateCheck& check)
{
    const cad::model::MateSide& side = (check.side == 2) ? mate.b : mate.a;
    switch (check.error) {
    case cad::model::MateCheckError::none:
        return std::string();
    case cad::model::MateCheckError::bad_instance:
        return std::string(detail::instance_name(instances, side.instance)) + " has no part";
    case cad::model::MateCheckError::no_face:
        return std::string(detail::instance_name(instances, side.instance)) + " has no face " +
               side.face;
    case cad::model::MateCheckError::fails:
        switch (check.face.error) {
        case cad::ops::FaceMateError::apart:
            return cad::check::size_text(check.face.gap) + " mm apart";
        case cad::ops::FaceMateError::wrong_surface:
            return (mate.kind == cad::model::MateKind::concentric) ? "needs two round faces"
                                                                   : "needs two plane faces";
        case cad::ops::FaceMateError::same_way:
            return "the faces look the same way";
        case cad::ops::FaceMateError::bad_tol:
            return "bad tolerance";
        case cad::ops::FaceMateError::bad_face:
            return "bad face";
        case cad::ops::FaceMateError::bad_transform:
            return "bad placement";
        case cad::ops::FaceMateError::none:
            break;
        }
        break;
    }
    return "fails";
}

// One line with its '\n': "ok   " when check.error is none, else "FAIL " followed by the reason; then
// name + ":" + line + ":" + column + ": " from the mate's own statement in tree, then mate_text. The
// reason is added only when the line is not ok.
inline std::string mate_line(const cad::lang::SyntaxTree& tree, std::string_view name,
                             const cad::model::MateRecord& mate,
                             std::span<const cad::model::InstanceRecord> instances,
                             const cad::model::MateCheck& check)
{
    const bool ok = (check.error == cad::model::MateCheckError::none);
    const auto& stmt = tree.statements[static_cast<std::size_t>(mate.stmt)];
    std::string out = ok ? "ok   " : "FAIL ";
    out += name;
    out += ':';
    out += std::to_string(stmt.line);
    out += ':';
    out += std::to_string(stmt.column);
    out += ": ";
    out += mate_text(mate, instances);
    if (!ok) {
        out += ": ";
        out += mate_reason(mate, instances, check);
    }
    out += '\n';
    return out;
}

// The whole report: the line of every mate that failed, plus the line of every mate when `all` is true,
// in the order of mates, then N + " mate checked, " (N == 1) or " mates checked, " and K +
// " failed\n", where N is mates.size() and K counts the checks whose error is not none whether or not
// `all` is true. No mates gives "0 mates checked, 0 failed\n".
//
// Requires: checks.size() == mates.size() and checks[i] is the answer for mates[i].
inline std::string mates_report(const cad::lang::SyntaxTree& tree, std::string_view name,
                                std::span<const cad::model::MateRecord> mates,
                                std::span<const cad::model::InstanceRecord> instances,
                                std::span<const cad::model::MateCheck> checks, bool all)
{
    std::string out;
    std::size_t failed = 0;
    for (std::size_t i = 0; i < mates.size(); ++i) {
        const bool ok = (checks[i].error == cad::model::MateCheckError::none);
        if (!ok)
            ++failed;
        if (all || !ok)
            out += mate_line(tree, name, mates[i], instances, checks[i]);
    }
    out += std::to_string(mates.size());
    out += (mates.size() == 1) ? " mate checked, " : " mates checked, ";
    out += std::to_string(failed);
    out += " failed\n";
    return out;
}

} // namespace cad::cli
