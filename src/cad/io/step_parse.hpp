// cad/io/step_parse.hpp — the header records and DATA instances of an ISO 10303-21 (STEP) file.
//
// What it reads: the whole text of a STEP file, over the tokens of lex_step (step_lex.hpp, T-439),
// into the header section's records and the DATA section's instances. Each instance is its number
// and one or more entity records (a complex instance has several); each record is a name and a tree
// of parameters stored flat. Nothing is interpreted: no string decoding, no numbers, no schema, so
// this is D-066 layer 2 and interpretation is layer 3.
//
// Grammar, as Part 21 writes it (a section keyword matches only when its token's text is exactly
// that word; a keyword token is not a user keyword):
//
//   file       = "ISO-10303-21" ";" "HEADER" ";" { header_rec ";" } "ENDSEC" ";"
//                "DATA" [ "(" params ")" ] ";" { instance } "ENDSEC" ";"
//                "END-ISO-10303-21" ";" end
//   header_rec = keyword "(" params ")"
//   instance   = entity "=" ( record | "(" record { record } ")" ) ";"
//   record     = (keyword | user_keyword) "(" params ")"
//   params     = [ param { "," param } ]
//   param      = integer | real | string | enumeration | binary | entity | "$" | "*"
//                | "(" params ")" | (keyword | user_keyword) "(" param ")"
//
// The tokens are read left to right and the first token where the grammar fails is the error, at
// that token's line and column. DATA's own parameters (Part 21 edition 3) are read and dropped.
//
// Storage: every parameter value of the header records and of the instances' records is in StepData
//::params exactly once and nothing else. A record's parameters are contiguous there, an instance's
// records are contiguous in StepData::records, and a parameter's children are contiguous in params —
// a child's own children are elsewhere in the array (a list's children are appended when its ")" is
// read, so the descendants of a child come before the child's own block). Text stays in the caller's
// string: every std::string_view in the result points into text, except the "(" a list carries.
//
// Errors, in the order they are looked for:
//   1. lex: lex_step's error, with lex_error, its line and column.
//   2. grammar, left to right:
//      bad_structure — a token where a section keyword, one of their ';', the end token after the
//          last ';', or the start of a header record is expected (in HEADER, a token that is neither
//          "ENDSEC" nor a keyword). So a second DATA section and anything after "END-ISO-10303-21;"
//          are bad_structure.
//      bad_instance — in DATA, a token that is neither "ENDSEC" nor an entity where an instance
//          should start; and in a header record or an instance, outside its parameters: a missing
//          "=", a record name, its "(", the ")" of a complex instance (which needs at least one
//          record, so "#1=();" fails at the ")"), a missing ";".
//      bad_param — inside parameters (between a record's "(" and its ")"): a token that starts no
//          param, a missing "," or ")", a typed value without "(" or without exactly one param.
//      bad_id — an entity token whose digits do not fit std::uint64_t (std::from_chars, base 10,
//          must read all the digits), as an instance number or as a reference.
//   3. After the whole file is read, duplicate_id: the error is at the '#' of the instance that is
//      the second definition of its id and comes first in the file among all such second definitions.
//   4. Then undefined_ref: walking the instances in file order, their records in order, each
//      record's parameters in order and depth first into lists and typed values, the first reference
//      whose id step_find does not find, at that reference's line and column. References in header
//      records and in DATA's own parameters are not checked.
//   On any error every vector of the result is empty.
//
// Why: ids may appear in any order and be referenced before they are defined (D-066 points 6 to 9),
// so references are checked only once the whole DATA section is read. The flat parameter array keeps
// a file of a million instances down to a few allocations and lets the tree be walked by index. One
// DATA section, because AP242 files carry one and more would need schema logic this reader does not
// have.
//
// Cost: O(tokens + instances log instances) — one pass over the tokens and a sort of the ids.
// Thread safety: reads its input only; the result belongs to the caller.
// Decisions: D-066, D-004.
#pragma once

#include <algorithm>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <string_view>
#include <vector>

#include "cad/io/step_lex.hpp"

namespace cad::io {

// What one parameter value is. A reference is "#12" (another instance), unset is "$" (no value),
// derived is "*" (the value comes from context), list is "(...)" and typed is a type name with one
// parameter, as in LENGTH_MEASURE(1.5).
enum class StepParamKind : std::uint8_t {
  integer, real, string, enumeration, binary, reference, unset, derived, list, typed,
};

// One parameter value. Its children, when it has any, are params[first .. first + count).
struct StepParam {
  StepParamKind kind = StepParamKind::unset;
  std::string_view text;    // the token's text: "12", "1.5", "'a''b'", ".T.", "\"0F\"", "#12", "$",
                            // "*"; "(" for a list; the type name for typed ("LENGTH_MEASURE")
  std::uint64_t ref = 0;    // reference: the instance number
  std::uint32_t first = 0;  // list and typed: index in StepData::params of the first child
  std::uint32_t count = 0;  // list: the number of children; typed: 1; others 0
  std::uint32_t line = 0;   // of the parameter's first token
  std::uint32_t column = 0;
};

// An entity record: its name as written and its parameters at params[first .. first + count).
struct StepRecord {
  std::string_view name;    // the entity name as written ("CARTESIAN_POINT", "!EXT")
  std::uint32_t first = 0;  // its parameters: params[first .. first + count)
  std::uint32_t count = 0;
};

// One instance of the DATA section: "#5 = ..." with one record, or "#5 = (a(1) b(2));" with two.
struct StepInstance {
  std::uint64_t id = 0;               // the number after '#'
  std::uint32_t first_record = 0;     // its records: records[first_record .. + record_count)
  std::uint32_t record_count = 0;     // 1 for a simple instance, the number of records of a complex one
  std::uint32_t line = 0;             // of its '#'
  std::uint32_t column = 0;
};

// Why the parse stopped. none means the whole file parsed and every reference resolves.
enum class StepParseError : std::uint8_t {
  none,
  lex,            // lex_step failed: lex_error, line and column are its
  bad_structure,  // the sections: ISO-10303-21; HEADER; ... ENDSEC; DATA; ... ENDSEC; END-ISO-10303-21;
  bad_instance,   // an instance or a header record not of the form below
  bad_param,      // a parameter not of the form below
  bad_id,         // an instance number or reference that does not fit std::uint64_t
  duplicate_id,   // an instance number defined twice
  undefined_ref,  // a reference to an instance number never defined
};

// The outcome of reading a whole STEP file. Every std::string_view points into the text passed to
// parse_step, which the caller must keep alive.
struct StepData {
  StepParseError error = StepParseError::none;
  StepLexError lex_error = StepLexError::none;
  std::uint32_t line = 0;               // on error: where; 0 on success
  std::uint32_t column = 0;
  std::vector<StepRecord> header;       // the header section's records, in file order
  std::vector<StepInstance> instances;  // the DATA instances, in file order
  std::vector<StepRecord> records;      // every instance's records
  std::vector<StepParam> params;        // every parameter value of header and data records
  std::vector<std::uint32_t> by_id;     // indices into instances, sorted by id
};

// The index in d.instances of the instance numbered id, or 0xFFFFFFFF when there is none.
// Input: d as returned by parse_step (a d carrying an error has no instances, so finds nothing);
// id needs no tolerance — an id is an integer. A binary search of d.by_id: O(log instances).
// Thread safety: reads d only.
inline std::uint32_t step_find(const StepData& d, std::uint64_t id);

// Reads a whole STEP file: its header records and its DATA instances, with the grammar, the storage
// and the errors of this file's header.
//
// Input: the whole file text, read as bytes; no encoding is assumed and none is checked.
// Returns: error none with header, instances, records, params and by_id filled and line and column
// 0; or the error, its line and column and every vector empty. An id or reference whose digits do
// not fit std::uint64_t is bad_id, never a wrapped number.
// Cost and thread safety: see this file's header.
inline StepData parse_step(std::string_view text) {
  // Recursive descent over the tokens. Members are the cursor and what has been read so far; every
  // bool member returns false on failure, having recorded the reason in `out`.
  struct reader {
    const std::vector<StepToken>& tok;
    StepData out;
    std::vector<StepParam> params;   // the parameter values, in the storage order of this header
    std::vector<StepRecord> recs;    // every record of every instance
    std::size_t i = 0;               // the token being looked at

    static std::uint32_t narrow32(std::size_t v) { return static_cast<std::uint32_t>(v); }

    const StepToken& at() const { return tok[i]; }

    bool fail_at(StepParseError why, std::uint32_t line_, std::uint32_t column_) {
      out.error = why;
      out.line = line_;
      out.column = column_;
      return false;
    }

    bool fail(StepParseError why, const StepToken& where) {
      return fail_at(why, where.line, where.column);
    }

    bool is_kw(std::string_view word) const {
      return at().kind == StepTokenKind::keyword && at().text == word;
    }
    bool eat_kw(std::string_view word) {
      if (!is_kw(word)) {
        return false;
      }
      ++i;
      return true;
    }
    bool eat(StepTokenKind kind) {
      if (at().kind != kind) {
        return false;
      }
      ++i;
      return true;
    }

    // The number of an entity token: its digits, all of them, in base 10. False when they do not fit.
    static bool id_of(std::string_view token, std::uint64_t& value) {
      const char* const begin = token.data() + 1;
      const char* const end = token.data() + token.size();
      const std::from_chars_result r = std::from_chars(begin, end, value);
      return r.ec == std::errc() && r.ptr == end;
    }

    // One parameter. Its children, when it has any, are appended to params before the parameter
    // itself is returned, so they come to lie just below the block its first and count describe.
    bool param(StepParam& result) {
      const StepToken& t = at();
      result = StepParam{};
      result.line = t.line;
      result.column = t.column;
      result.text = t.text;
      switch (t.kind) {
        case StepTokenKind::integer:
          result.kind = StepParamKind::integer;
          ++i;
          return true;
        case StepTokenKind::real:
          result.kind = StepParamKind::real;
          ++i;
          return true;
        case StepTokenKind::string:
          result.kind = StepParamKind::string;
          ++i;
          return true;
        case StepTokenKind::enumeration:
          result.kind = StepParamKind::enumeration;
          ++i;
          return true;
        case StepTokenKind::binary:
          result.kind = StepParamKind::binary;
          ++i;
          return true;
        case StepTokenKind::dollar:
          result.kind = StepParamKind::unset;
          ++i;
          return true;
        case StepTokenKind::star:
          result.kind = StepParamKind::derived;
          ++i;
          return true;
        case StepTokenKind::entity: {
          std::uint64_t id = 0;
          if (!id_of(t.text, id)) {
            return fail(StepParseError::bad_id, t);
          }
          result.kind = StepParamKind::reference;
          result.ref = id;
          ++i;
          return true;
        }
        case StepTokenKind::lparen: {
          result.kind = StepParamKind::list;
          result.text = "(";
          ++i;
          std::vector<StepParam> kids;
          if (!param_list(kids)) {
            return false;
          }
          result.first = narrow32(params.size());
          result.count = narrow32(kids.size());
          params.insert(params.end(), kids.begin(), kids.end());
          return true;
        }
        case StepTokenKind::keyword:
        case StepTokenKind::user_keyword: {
          result.kind = StepParamKind::typed;
          ++i;
          if (!eat(StepTokenKind::lparen)) {
            return fail(StepParseError::bad_param, at());
          }
          StepParam child;
          if (!param(child)) {
            return false;
          }
          if (!eat(StepTokenKind::rparen)) {
            return fail(StepParseError::bad_param, at());
          }
          result.first = narrow32(params.size());
          result.count = 1;
          params.push_back(child);
          return true;
        }
        default:
          return fail(StepParseError::bad_param, t);
      }
    }

    // The params rule, up to and including the ")" that closes it. The parameter values go to
    // `dest`; their children go straight to params.
    bool param_list(std::vector<StepParam>& dest) {
      if (eat(StepTokenKind::rparen)) {
        return true;
      }
      for (;;) {
        StepParam p;
        if (!param(p)) {
          return false;
        }
        dest.push_back(p);
        if (eat(StepTokenKind::comma)) {
          continue;
        }
        if (eat(StepTokenKind::rparen)) {
          return true;
        }
        return fail(StepParseError::bad_param, at());
      }
    }

    // One record. Its name is a keyword or, when `keyword_only` is false, a user keyword; a header
    // record's name is a keyword only. The record goes to `dest`.
    bool record(bool keyword_only, std::vector<StepRecord>& dest) {
      const StepToken& name = at();
      const bool ok_name = name.kind == StepTokenKind::keyword ||
                           (name.kind == StepTokenKind::user_keyword && !keyword_only);
      if (!ok_name) {
        return fail(StepParseError::bad_instance, name);
      }
      ++i;
      if (!eat(StepTokenKind::lparen)) {
        return fail(StepParseError::bad_instance, at());
      }
      std::vector<StepParam> vals;
      if (!param_list(vals)) {
        return false;
      }
      StepRecord r;
      r.name = name.text;
      r.first = narrow32(params.size());
      r.count = narrow32(vals.size());
      params.insert(params.end(), vals.begin(), vals.end());
      dest.push_back(r);
      return true;
    }

    // One instance: its number, one record or a parenthesised group of them, and its ';'.
    bool instance() {
      const StepToken& hash = at();
      std::uint64_t id = 0;
      if (!id_of(hash.text, id)) {
        return fail(StepParseError::bad_id, hash);
      }
      ++i;
      if (!eat(StepTokenKind::equals)) {
        return fail(StepParseError::bad_instance, at());
      }
      StepInstance inst;
      inst.id = id;
      inst.line = hash.line;
      inst.column = hash.column;
      inst.first_record = narrow32(recs.size());
      if (at().kind == StepTokenKind::lparen) {
        ++i;
        std::uint32_t n = 0;
        while (at().kind != StepTokenKind::rparen) {
          if (!record(false, recs)) {
            return false;
          }
          ++n;
        }
        if (n == 0) {
          return fail(StepParseError::bad_instance, at());
        }
        ++i;
        inst.record_count = n;
      } else {
        if (!record(false, recs)) {
          return false;
        }
        inst.record_count = 1;
      }
      if (!eat(StepTokenKind::semicolon)) {
        return fail(StepParseError::bad_instance, at());
      }
      out.instances.push_back(inst);
      return true;
    }

    // The whole file, the grammar of this header.
    bool file() {
      if (!eat_kw("ISO-10303-21") || !eat(StepTokenKind::semicolon) || !eat_kw("HEADER") ||
          !eat(StepTokenKind::semicolon)) {
        return fail(StepParseError::bad_structure, at());
      }
      while (!eat_kw("ENDSEC")) {
        if (at().kind != StepTokenKind::keyword) {
          return fail(StepParseError::bad_structure, at());
        }
        if (!record(true, out.header)) {
          return false;
        }
        if (!eat(StepTokenKind::semicolon)) {
          return fail(StepParseError::bad_instance, at());
        }
      }
      if (!eat(StepTokenKind::semicolon) || !eat_kw("DATA")) {
        return fail(StepParseError::bad_structure, at());
      }
      if (eat(StepTokenKind::lparen)) {
        // DATA's own parameters: read for the grammar, then dropped.
        std::vector<StepParam> kept;
        kept.swap(params);
        std::vector<StepParam> dropped;
        const bool ok = param_list(dropped);
        kept.swap(params);
        if (!ok) {
          return false;
        }
      }
      if (!eat(StepTokenKind::semicolon)) {
        return fail(StepParseError::bad_structure, at());
      }
      while (!eat_kw("ENDSEC")) {
        if (at().kind != StepTokenKind::entity) {
          return fail(StepParseError::bad_instance, at());
        }
        if (!instance()) {
          return false;
        }
      }
      if (!eat(StepTokenKind::semicolon) || !eat_kw("END-ISO-10303-21") ||
          !eat(StepTokenKind::semicolon) || at().kind != StepTokenKind::end) {
        return fail(StepParseError::bad_structure, at());
      }
      return true;
    }

    // Every reference of every instance record, in file order and depth first. False at the first
    // one with no instance of that number, having recorded where.
    bool refs_resolve() {
      for (const StepInstance& inst : out.instances) {
        const std::uint32_t last = inst.first_record + inst.record_count;
        for (std::uint32_t r = inst.first_record; r < last; ++r) {
          const StepRecord& rec = out.records[r];
          const std::uint32_t end = rec.first + rec.count;
          for (std::uint32_t p = rec.first; p < end; ++p) {
            if (!refs_at(p)) {
              return false;
            }
          }
        }
      }
      return true;
    }

    bool refs_at(std::uint32_t p) {
      const StepParam& q = out.params[p];
      if (q.kind == StepParamKind::reference && step_find(out, q.ref) == 0xFFFFFFFFU) {
        return fail_at(StepParseError::undefined_ref, q.line, q.column);
      }
      const std::uint32_t end = q.first + q.count;
      for (std::uint32_t c = q.first; c < end; ++c) {
        if (!refs_at(c)) {
          return false;
        }
      }
      return true;
    }
  };

  StepLex lex = lex_step(text);
  if (lex.error != StepLexError::none) {
    StepData bad;
    bad.error = StepParseError::lex;
    bad.lex_error = lex.error;
    bad.line = lex.line;
    bad.column = lex.column;
    return bad;
  }

  reader r{lex.tokens, StepData{}, std::vector<StepParam>{}, std::vector<StepRecord>{}, 0};
  if (!r.file()) {
    StepData bad;
    bad.error = r.out.error;
    bad.line = r.out.line;
    bad.column = r.out.column;
    return bad;
  }
  r.out.records = std::move(r.recs);
  r.out.params = std::move(r.params);

  // The instances in id order. Instances of the same id keep their file order, which is what makes
  // the duplicate below the second definition of its id.
  std::vector<std::uint32_t>& order = r.out.by_id;
  order.resize(r.out.instances.size());
  for (std::size_t k = 0; k < order.size(); ++k) {
    order[k] = reader::narrow32(k);
  }
  const std::vector<StepInstance>& inst = r.out.instances;
  std::sort(order.begin(), order.end(), [&inst](std::uint32_t a, std::uint32_t b) {
    if (inst[a].id != inst[b].id) {
      return inst[a].id < inst[b].id;
    }
    return a < b;
  });

  // The earliest second definition of an id, over all ids defined more than once.
  std::uint32_t second = 0xFFFFFFFFU;
  for (std::size_t k = 0; k + 1 < order.size();) {
    const std::uint64_t id = inst[order[k]].id;
    if (inst[order[k + 1]].id != id) {
      ++k;
      continue;
    }
    std::size_t j = k + 2;
    while (j < order.size() && inst[order[j]].id == id) {
      ++j;
    }
    if (order[k + 1] < second) {
      second = order[k + 1];
    }
    k = j;
  }
  if (second != 0xFFFFFFFFU) {
    StepData bad;
    bad.error = StepParseError::duplicate_id;
    bad.line = inst[second].line;
    bad.column = inst[second].column;
    return bad;
  }

  if (!r.refs_resolve()) {
    StepData bad;
    bad.error = r.out.error;
    bad.line = r.out.line;
    bad.column = r.out.column;
    return bad;
  }

  r.out.error = StepParseError::none;
  r.out.line = 0;
  r.out.column = 0;
  return r.out;
}

// The index in d.instances of the instance numbered id, or 0xFFFFFFFF when there is none: a binary
// search of d.by_id, which is sorted by id. Reads d only.
inline std::uint32_t step_find(const StepData& d, std::uint64_t id) {
  constexpr std::uint32_t k_no_index = 0xFFFFFFFFU;
  std::size_t lo = 0;
  std::size_t hi = d.by_id.size();
  while (lo < hi) {
    const std::size_t mid = lo + (hi - lo) / 2;
    if (d.instances[d.by_id[mid]].id < id) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  if (lo == d.by_id.size() || d.instances[d.by_id[lo]].id != id) {
    return k_no_index;
  }
  return d.by_id[lo];
}

}  // namespace cad::io
