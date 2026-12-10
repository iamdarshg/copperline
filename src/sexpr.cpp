#include "router/sexpr.h"

#include <stdexcept>

namespace copperline {

std::string SexprNode::head() const {
    if (is_atom) return atom;
    if (!children.empty() && children.front()->is_atom) return children.front()->atom;
    return "";
}

const SexprNode* SexprNode::find_child(const std::string& head) const {
    for (const auto& c : children) {
        if (!c->is_atom && c->head() == head) return c.get();
    }
    return nullptr;
}

std::vector<const SexprNode*> SexprNode::find_all(const std::string& head) const {
    std::vector<const SexprNode*> out;
    for (const auto& c : children) {
        if (!c->is_atom && c->head() == head) out.push_back(c.get());
    }
    return out;
}

namespace {

class Lexer {
  public:
    explicit Lexer(const std::string& text) : s_(text) {}

    // Returns false at end of input.
    bool next(std::string& token, bool& is_paren) {
        skip_space_and_comments();
        if (pos_ >= s_.size()) return false;
        char c = s_[pos_];
        if (c == '(' || c == ')') {
            token = std::string(1, c);
            is_paren = true;
            ++pos_;
            return true;
        }
        if (c == '"') {
            // Specctra's parser directive names the quote character itself:
            //   (parser (string_quote ") (space_in_quoted_tokens on))
            // A `"` that closes straight into `)` (optionally after spaces) is
            // therefore the quote CHARACTER, not an unterminated string.
            std::size_t look = pos_ + 1;
            while (look < s_.size() && (s_[look] == ' ' || s_[look] == '\t')) ++look;
            if (look < s_.size() && s_[look] == ')') {
                token = "\"";
                is_paren = false;
                ++pos_;
                return true;
            }
            token = parse_quoted();
            is_paren = false;
            return true;
        }
        std::size_t start = pos_;
        while (pos_ < s_.size() && !is_delim(s_[pos_])) ++pos_;
        token = s_.substr(start, pos_ - start);
        is_paren = false;
        return true;
    }

  private:
    const std::string& s_;
    std::size_t pos_ = 0;

    static bool is_delim(char c) {
        return c == '(' || c == ')' || c == '"' || c == ' ' || c == '\t' || c == '\n' ||
               c == '\r';
    }

    void skip_space_and_comments() {
        while (pos_ < s_.size()) {
            char c = s_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
                ++pos_;
            } else if (c == '#') {
                // Comment to end of line.
                while (pos_ < s_.size() && s_[pos_] != '\n') ++pos_;
            } else {
                break;
            }
        }
    }

    std::string parse_quoted() {
        ++pos_;  // opening quote
        std::string out;
        while (true) {
            if (pos_ >= s_.size()) throw std::runtime_error("unterminated string in s-expr");
            char c = s_[pos_++];
            if (c == '"') break;
            if (c == '\\' && pos_ < s_.size()) {
                char e = s_[pos_++];
                switch (e) {
                    case 'n': out += '\n'; break;
                    case 't': out += '\t'; break;
                    case 'r': out += '\r'; break;
                    default: out += e; break;
                }
            } else {
                out += c;
            }
        }
        return out;
    }
};

class Parser {
  public:
    explicit Parser(const std::string& text) : lex_(text) {
        advance();
    }

    std::unique_ptr<SexprNode> run() {
        auto root = SexprNode::list_node();
        while (have_) {
            root->children.push_back(parse_node());
        }
        return root;
    }

  private:
    Lexer lex_;
    bool have_ = false;
    std::string token_;
    bool is_paren_ = false;

    void advance() { have_ = lex_.next(token_, is_paren_); }

    std::unique_ptr<SexprNode> parse_node() {
        if (!have_) throw std::runtime_error("unexpected end of s-expr");
        if (is_paren_) {
            if (token_ == "(") {
                advance();
                auto list = SexprNode::list_node();
                while (have_ && !(is_paren_ && token_ == ")")) {
                    list->children.push_back(parse_node());
                }
                if (!have_) throw std::runtime_error("unbalanced parens in s-expr");
                advance();  // consume ')'
                return list;
            }
            throw std::runtime_error("unexpected ')' in s-expr");
        }
        auto node = SexprNode::atom_node(token_);
        advance();
        return node;
    }
};

}  // namespace

std::unique_ptr<SexprNode> parse_sexpr(const std::string& text) { return Parser(text).run(); }

namespace {

bool atom_is_bare(const std::string& a) {
    if (a.empty()) return false;
    for (char c : a) {
        if (c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '(' || c == ')' ||
            c == '"')
            return false;
    }
    return true;
}

void append_atom(std::string& out, const std::string& a) {
    // Quote only where the syntax REQUIRES it, and preserve the authored
    // distinction otherwise. Three failure modes, each measured:
    //
    //   * A numeric token must stay bare. `(net "7")` and `(xy "0.6" "0.6")`
    //     both make the file unloadable.
    //   * A keyword-valued atom must stay bare too -- `(hatch edge 0.5)` and
    //     `(fill yes ...)`. Quoting them is just as fatal as quoting a number.
    //   * A layer name like `In2.Cu` must be QUOTED. Left bare it parses as a
    //     symbol, and a carried-through zone silently detaches from its layer.
    //
    // The distinguishing property is not "looks numeric" but "contains a
    // character that cannot appear in a bare symbol". Only `[A-Za-z0-9_]` is
    // safe unquoted; anything else (a dot, a dash, a space, a bracket) gets
    // quoted and escaped.
    bool bare = !a.empty();
    for (char c : a) {
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                        (c >= '0' && c <= '9') || c == '_';
        if (!ok) {
            bare = false;
            break;
        }
    }
    if (bare) {
        out += a;
        return;
    }
    // A plain number may keep a leading '-' and a single '.'.
    bool numeric = !a.empty();
    int dots = 0;
    for (std::size_t i = 0; i < a.size() && numeric; ++i) {
        char c = a[i];
        if (c == '-' && i == 0) continue;
        if (c == '.') { ++dots; if (dots > 1) numeric = false; continue; }
        if (c < '0' || c > '9') numeric = false;
    }
    if (numeric) {
        out += a;
        return;
    }
    out += '"';
    for (char c : a) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\t': out += "\\t"; break;
            case '\r': out += "\\r"; break;
            default: out += c; break;
        }
    }
    out += '"';
}

}  // namespace

std::string to_sexpr_text(const SexprNode& node) {
    std::string out;
    if (node.is_atom) {
        append_atom(out, node.atom);
        return out;
    }
    out += '(';
    for (std::size_t i = 0; i < node.children.size(); ++i) {
        if (i != 0) out += ' ';
        // The HEAD of a list is the construct's keyword -- `zone`, `layer`,
        // `pts`, `xy`, `fp_rect` -- and KiCad requires it BARE. Quoting it
        // produces `("zone" ...)` and the whole file fails to load, which is
        // how an always-quote serializer broke every export. Only the atoms
        // that carry VALUES are quoted.
        const SexprNode& child = *node.children[i];
        if (i == 0 && child.is_atom)
            out += child.atom;
        else
            out += to_sexpr_text(child);
    }
    out += ')';
    return out;
}

}  // namespace copperline
