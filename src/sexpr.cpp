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
    bool next(std::string& token, bool& is_paren, bool& was_quoted) {
        was_quoted = false;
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
            was_quoted = true;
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
    bool was_quoted_ = false;

    void advance() { have_ = lex_.next(token_, is_paren_, was_quoted_); }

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
        node->quoted = was_quoted_;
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

void append_atom(std::string& out, const std::string& a, bool quoted) {
    // Re-emit with the SAME quoting the source used. Guessing from characters
    // cannot work, and every wrong guess was a shipped bug:
    //
    //   * `(net_name GND)` -- `GND` is a string field, but it looks exactly like
    //     the keyword `yes`. A character test leaves it bare and KiCad rejects
    //     the zone. This is what silently dropped 7 of edf-esc's 11 zones.
    //   * `(layer "In2.Cu)` must be quoted, same reason, and a bare `In2.Cu`
    //     additionally reads as a symbol rather than a layer name.
    //   * `(net "7")` and `(xy "0.6" "0.6")` -- numbers must stay bare.
    //
    // The parser now records whether each token was quoted, so the writer does
    // not have to infer anything.
    if (!quoted) {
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
        append_atom(out, node.atom, node.quoted);
        return out;
    }
    out += '(';
    for (std::size_t i = 0; i < node.children.size(); ++i) {
        if (i != 0) out += ' ';
        // Every atom re-emits with its authored quoting, HEAD included. A
        // list's head is the construct keyword (`zone`, `fp_rect`) and is
        // therefore bare in the source, so it comes back bare without needing
        // a special case -- and a head that WAS quoted is preserved too.
        out += to_sexpr_text(*node.children[i]);
    }
    out += ')';
    return out;
}

}  // namespace copperline
