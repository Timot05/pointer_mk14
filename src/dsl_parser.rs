use crate::dsl_token::Token;
use crate::evaluator::{Program, Item, Expr, Literal, InfixOp, LetBinding, Ident, Span, S, Block};
use logos::Logos;

#[derive(Debug, Clone)]
pub struct ParseError {
    pub message: String,
    pub position: usize,
}

pub struct Parser {
    tokens: Vec<(Token, usize, usize)>, // token, start, end
    index: usize,
    errors: Vec<ParseError>,
}

impl Parser {
    pub fn new(input: &str) -> Self {
        let mut lexer = crate::dsl_token::Token::lexer(input);
        let tokens: Vec<_> = std::iter::from_fn(|| {
            let token = lexer.next()?;
            let span = lexer.span();
            match token {
                Ok(tok) => Some((tok, span.start, span.end)),
                Err(()) => None, // Skip error tokens
            }
        })
        .collect();
        
        Self {
            tokens,
            index: 0,
            errors: Vec::new(),
        }
    }

    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.index).map(|(tok, _, _)| tok)
    }

    fn next(&mut self) -> Option<Token> {
        if self.index < self.tokens.len() {
            let token = self.tokens[self.index].0.clone();
            self.index += 1;
            Some(token)
        } else {
            None
        }
    }

    fn expect(&mut self, expected: Token) -> Result<(), ParseError> {
        match self.next() {
            Some(tok) if tok == expected => Ok(()),
            Some(tok) => {
                let pos = self.tokens.get(self.index.saturating_sub(1))
                    .map(|(_, start, _)| *start)
                    .unwrap_or(0);
                Err(ParseError {
                    message: format!("Expected {:?}, found {:?}", expected, tok),
                    position: pos,
                })
            }
            None => {
                let pos = self.tokens.last()
                    .map(|(_, _, end)| *end)
                    .unwrap_or(0);
                Err(ParseError {
                    message: format!("Expected {:?}, found end of input", expected),
                    position: pos,
                })
            }
        }
    }

    fn skip_newlines(&mut self) {
        while matches!(self.peek(), Some(&Token::Newline)) {
            self.next();
        }
    }

    fn skip_separators(&mut self) {
        while matches!(self.peek(), Some(&Token::Newline) | Some(&Token::Semicolon)) {
            self.next();
        }
    }

    fn parse_module(&mut self) -> Program {
        let mut items = Vec::new();
        loop {
            self.skip_separators();
            if let Some(item) = self.parse_item() {
                items.push(item);
            } else {
                break;
            }
        }
        
        Program { items }
    }

    fn parse_item(&mut self) -> Option<Item> {
        match self.peek()? {
            Token::Let => {
                let start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                self.next(); // consume 'let'
                let name_str = self.parse_identifier_string()?;
                let name_span = self.get_current_span();
                let first_name = Ident { name: name_str, span: name_span };

                // Parse comma-separated names for tuple destructuring: let a, b = ...
                let mut names = vec![first_name];
                while matches!(self.peek(), Some(&Token::Comma)) {
                    self.next(); // consume ','
                    let n = self.parse_identifier_string()?;
                    let sp = self.get_current_span();
                    names.push(Ident { name: n, span: sp });
                }

                self.expect(Token::Equals).ok()?;
                self.skip_newlines();

                // Handle function definition: let name = fun params -> body end
                if let Some(&Token::Fun) = self.peek() {
                    self.next(); // consume 'fun'
                    let lambda_expr = self.parse_fun_expr()?;
                    let value_span = Span { start, end: self.get_current_span().end };
                    let value = S { node: lambda_expr, span: value_span };
                    let binding = LetBinding { names, value };
                    let binding_span = Span { start, end: self.get_current_span().end };
                    return Some(Item::Let(S { node: binding, span: binding_span }));
                }

                // Parse the value expression
                let value_start = self.get_token_span().start;
                let value_expr = self.parse_expr()?;
                let value_end = self.get_current_span().end;
                let value = S { node: value_expr, span: Span { start: value_start, end: value_end } };
                let binding = LetBinding { names, value };
                let binding_span = Span { start, end: self.get_current_span().end };
                Some(Item::Let(S { node: binding, span: binding_span }))
            }
            Token::Dup => {
                let span = self.get_token_span();
                self.next(); // consume 'dup'
                Some(Item::Dup(span))
            }
            // "drop" is now a builtin function, parsed as an expression
            Token::Swap => {
                let span = self.get_token_span();
                self.next(); // consume 'swap'
                Some(Item::Swap(span))
            }
            Token::Rotate => {
                let span = self.get_token_span();
                self.next(); // consume 'rotate'
                Some(Item::Rotate(span))
            }
            _ => {
                // Try to parse as expression statement
                let expr_start = self.get_token_span().start;
                let expr = self.parse_expr()?;
                let expr_end = self.get_current_span().end;
                Some(Item::Expr(S { node: expr, span: Span { start: expr_start, end: expr_end } }))
            }
        }
    }
    
    fn get_current_span(&self) -> Span {
        if let Some((_, start, end)) = self.tokens.get(self.index.saturating_sub(1)) {
            Span { start: *start, end: *end }
        } else {
            Span { start: 0, end: 0 }
        }
    }
    
    fn get_token_span(&self) -> Span {
        if let Some((_, start, end)) = self.tokens.get(self.index) {
            Span { start: *start, end: *end }
        } else {
            Span { start: 0, end: 0 }
        }
    }
    
    #[allow(dead_code)]
    fn program_to_expr(&self, program: &Program) -> Expr {
        // Convert a program to an expression (for lambda bodies)
        // This is a simplification - in reality we might want Block(Program)
        if program.items.is_empty() {
            Expr::Literal(Literal::Unit)
        } else if program.items.len() == 1 {
            match &program.items[0] {
                Item::Expr(e) => e.node.clone(),
                _ => Expr::Literal(Literal::Unit),
            }
        } else {
            Expr::Block(Block { items: program.items.clone() })
        }
    }


    fn parse_expr(&mut self) -> Option<Expr> {
        self.parse_pipe_expr()
    }

    // Parse pipe (|>) and compose (>>) operators — lowest precedence above semicolons
    fn parse_pipe_expr(&mut self) -> Option<Expr> {
        let start = self.get_token_span().start;
        let mut left = self.parse_additive_expr()?;
        let mut left_end = self.get_current_span().end;

        loop {
            let op = match self.peek() {
                Some(Token::Pipe) => InfixOp::Pipe,
                Some(Token::Compose) => InfixOp::Compose,
                _ => break,
            };
            self.next(); // consume |> or >>
            self.skip_newlines();
            let right_start = self.get_token_span().start;
            let right = self.parse_additive_expr()?;
            let right_end = self.get_current_span().end;
            let left_span = Span { start, end: left_end };
            let right_span = Span { start: right_start, end: right_end };
            left = Expr::Infix {
                op,
                lhs: Box::new(S { node: left, span: left_span }),
                rhs: Box::new(S { node: right, span: right_span }),
            };
            left_end = right_end;
        }

        Some(left)
    }
    
    // Helper: check if a token can start an expression atom
    #[allow(dead_code)]
    fn can_start_expr_atom(tok: Option<&Token>) -> bool {
        matches!(tok,
            Some(Token::Identifier(_)) |
            Some(Token::Float(_)) |
            Some(Token::Integer(_)) |
            Some(Token::String(_)) |
            Some(Token::LeftParen) |
            Some(Token::LeftBracket) |
            Some(Token::Pop) |
            Some(Token::Question) |
            Some(Token::Bang)
        )
    }

    /// Check if the current token is directly adjacent to the following token (no whitespace).
    fn curr_adjacent_to_next(&self) -> bool {
        match (self.tokens.get(self.index), self.tokens.get(self.index + 1)) {
            (Some((_, _, curr_end)), Some((_, next_start, _))) => *curr_end == *next_start,
            _ => false,
        }
    }

    /// Check if the previous token is directly adjacent to the next token (no whitespace).
    fn prev_adjacent_to_next(&self) -> bool {
        if self.index == 0 { return false; }
        let prev_end = self.tokens[self.index - 1].2;
        match self.tokens.get(self.index) {
            Some((_, next_start, _)) => prev_end == *next_start,
            None => false,
        }
    }

    /// Check if the next token can start a simple atom (number, identifier, paren group)
    /// AND is directly adjacent to the previous token (no whitespace).
    /// Used by ?/! to decide whether to grab an argument.
    fn is_start_of_atom(&self) -> bool {
        self.prev_adjacent_to_next() && matches!(self.peek(),
            Some(Token::Identifier(_)) |
            Some(Token::Float(_)) |
            Some(Token::Integer(_)) |
            Some(Token::LeftParen)
        )
    }

    /// Parse a single atom: number literal, identifier, or parenthesized expression.
    fn parse_atom(&mut self) -> Option<Expr> {
        match self.peek()?.clone() {
            Token::Float(v) => { self.next(); Some(Expr::Literal(Literal::Number(v))) }
            Token::Integer(v) => { self.next(); Some(Expr::Literal(Literal::Number(v as f64))) }
            Token::Identifier(name) => {
                let start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                self.next();
                let end = self.tokens.get(self.index.saturating_sub(1)).map(|(_, _, e)| *e).unwrap_or(0);
                Some(Expr::Variable(Ident { name, span: Span { start, end } }))
            }
            Token::LeftParen => {
                self.next(); // consume '('
                let expr = self.parse_expr()?;
                self.expect(Token::RightParen).ok()?;
                Some(expr)
            }
            _ => None,
        }
    }
    
    // Parse additive expressions (+, -) — binds looser than application
    fn parse_additive_expr(&mut self) -> Option<Expr> {
        let left = self.parse_application()?;

        let ops_and_rights: Vec<_> = std::iter::from_fn(|| {
            let op = match self.peek()? {
                Token::Plus => { self.next(); InfixOp::Add }
                Token::Minus => { self.next(); InfixOp::Sub }
                _ => return None,
            };
            let right = self.parse_application()?;
            Some((op, right))
        })
        .collect();

        Some(ops_and_rights.into_iter().fold(left, |left, (op, right)| {
            let span = self.get_current_span();
            Expr::Infix {
                op,
                lhs: Box::new(S { node: left, span }),
                rhs: Box::new(S { node: right, span }),
            }
        }))
    }

    // Parse function application: f arg1 arg2 arg3
    // This handles space-separated function arguments and converts to nested Apply
    fn parse_application(&mut self) -> Option<Expr> {
        let func_start = self.get_token_span().start;
        let mut func_expr = self.parse_mul_expr()?;
        let mut func_end = self.get_current_span().end;

        // Collect space-separated arguments
        // IMPORTANT: Stop at newlines to prevent multi-line function applications
        loop {
            match self.peek() {
                Some(&Token::Semicolon) |
                Some(&Token::Comma) |
                Some(&Token::End) |
                Some(&Token::RightParen) |
                Some(&Token::RightBrace) |
                Some(&Token::RightBracket) |
                Some(&Token::Equals) |
                Some(&Token::Arrow) |
                Some(&Token::Newline) |
                Some(&Token::Pipe) |
                Some(&Token::Compose) |
                Some(&Token::Plus) => break,  // Stop at separators, newlines, pipe/compose, and additive ops

                // Minus: only treat as negated argument if adjacent to next token (e.g. -PI),
                // otherwise stop and let parse_additive_expr handle it as subtraction
                Some(&Token::Minus) if !self.curr_adjacent_to_next() => break,

                // Stop at item-starters at top-level
                Some(&Token::Let) |
                Some(&Token::Module) |
                Some(&Token::Fun) |
                Some(&Token::Open) |
                Some(&Token::Publish) |
                Some(&Token::Dup) |
                Some(&Token::Swap) |
                Some(&Token::Rotate) => break,

                None => break,
                _ => {}
            }

            // Try to parse an argument
            let saved_index = self.index;
            let arg_start = self.get_token_span().start;
            if let Some(arg_expr) = self.parse_mul_expr() {
                let arg_end = self.get_current_span().end;
                // Convert to nested Apply: Apply(Apply(f, arg1), arg2)
                let func_span = Span { start: func_start, end: func_end };
                let arg_span = Span { start: arg_start, end: arg_end };
                func_expr = Expr::Apply(
                    Box::new(S { node: func_expr, span: func_span }),
                    Box::new(S { node: arg_expr, span: arg_span }),
                );
                func_end = arg_end;
            } else {
                // Can't parse argument, restore and stop
                self.index = saved_index;
                break;
            }
        }

        Some(func_expr)
    }

    fn parse_mul_expr(&mut self) -> Option<Expr> {
        let left = self.parse_unary_expr()?;

        let ops_and_rights: Vec<_> = std::iter::from_fn(|| {
            let op = match self.peek()? {
                Token::Star => { self.next(); InfixOp::Mul }
                Token::Slash => { self.next(); InfixOp::Div }
                _ => return None,
            };
            let right = self.parse_unary_expr()?;
            Some((op, right))
        })
        .collect();

        Some(ops_and_rights.into_iter().fold(left, |left, (op, right)| {
            let span = self.get_current_span();
            Expr::Infix {
                op,
                lhs: Box::new(S { node: left, span }),
                rhs: Box::new(S { node: right, span }),
            }
        }))
    }

    fn parse_unary_expr(&mut self) -> Option<Expr> {
        // Don't parse 'end' as an expression - it's a keyword
        if matches!(self.peek(), Some(&Token::End)) {
            return None;
        }

        let tok = self.peek()?.clone();
        match tok {
            Token::Minus => {
                let start_span = self.get_current_span();
                self.next(); // consume '-'
                let operand = self.parse_unary_expr()?;
                let end_span = self.get_current_span();
                let span = Span { start: start_span.start, end: end_span.end };
                let zero = S { node: Expr::Literal(Literal::Number(0.0)), span };
                let rhs = S { node: operand, span };
                Some(Expr::Infix {
                    lhs: Box::new(zero),
                    rhs: Box::new(rhs),
                    op: InfixOp::Sub,
                })
            }
            Token::Fun => {
                self.next(); // consume 'fun'
                self.parse_fun_expr()
            }
            Token::Question => {
                // ? is syntactic sugar for unknown; ?expr is unknown expr
                self.next(); // consume '?'
                let span = self.get_current_span();
                let unknown_ident = Ident { name: "unknown".to_string(), span };
                let arg = if self.is_start_of_atom() {
                    let a = self.parse_atom()?;
                    S { node: a, span: self.get_current_span() }
                } else {
                    S { node: Expr::Literal(Literal::Unit), span }
                };
                Some(Expr::Apply(
                    Box::new(S { node: Expr::Variable(unknown_ident.clone()), span: unknown_ident.span }),
                    Box::new(arg),
                ))
            }
            Token::Bang => {
                // ! is syntactic sugar for free; !expr is free expr
                self.next(); // consume '!'
                let span = self.get_current_span();
                let free_ident = Ident { name: "free".to_string(), span };
                let arg = if self.is_start_of_atom() {
                    let a = self.parse_atom()?;
                    S { node: a, span: self.get_current_span() }
                } else {
                    S { node: Expr::Literal(Literal::Unit), span }
                };
                Some(Expr::Apply(
                    Box::new(S { node: Expr::Variable(free_ident.clone()), span: free_ident.span }),
                    Box::new(arg),
                ))
            }
            Token::LeftParen => {
                self.next(); // consume '('
                // F#-style operator-as-function: (*), (+), (-), (/)
                if let Some(op_name) = match self.peek() {
                    Some(Token::Star) => Some("*"),
                    Some(Token::Plus) => Some("+"),
                    Some(Token::Minus) => Some("-"),
                    Some(Token::Slash) => Some("/"),
                    _ => None,
                } {
                    let saved = self.index;
                    self.next(); // consume operator
                    if matches!(self.peek(), Some(Token::RightParen)) {
                        self.next(); // consume ')'
                        let span = self.get_current_span();
                        return Some(Expr::Variable(Ident { name: op_name.to_string(), span }));
                    }
                    // Not `(op)`, backtrack and parse as normal grouped expression
                    self.index = saved;
                }
                // Check if this is empty parentheses () which means Unit
                if matches!(self.peek(), Some(&Token::RightParen)) {
                    self.next(); // consume ')'
                    Some(Expr::Literal(Literal::Unit))
                } else {
                    let first = self.parse_expr()?;
                    if matches!(self.peek(), Some(&Token::Comma)) {
                        let mut items = Vec::new();
                        let start_span = self.get_current_span();
                        items.push(S { node: first, span: start_span });
                        while matches!(self.peek(), Some(&Token::Comma)) {
                            self.next();
                            let expr = self.parse_expr()?;
                            let span = self.get_current_span();
                            items.push(S { node: expr, span });
                        }
                        self.expect(Token::RightParen).ok()?;
                        Some(Expr::Tuple(items))
                    } else {
                        self.expect(Token::RightParen).ok()?;
                        // Paren is just grouping, return the inner expr
                        Some(first)
                    }
                }
            }
            Token::LeftBracket => {
                self.next(); // consume '['
                let mut items: Vec<S<Expr>> = Vec::new();
                loop {
                    match self.peek() {
                        Some(Token::RightBracket) => {
                            self.next();
                            break;
                        }
                        Some(Token::Newline) | Some(Token::Semicolon) => {
                            self.next();
                            continue;
                        }
                        None => return None,
                        _ => {}
                    }

                    let start_span = self.get_current_span();
                    let expr = self.parse_pipe_expr()?;
                    let end_span = self.get_current_span();
                    items.push(S { node: expr, span: Span { start: start_span.start, end: end_span.end } });

                    match self.peek() {
                        Some(Token::RightBracket) => {
                            self.next();
                            break;
                        }
                        Some(Token::Newline) | Some(Token::Semicolon) => {
                            self.next();
                        }
                        None => break,
                        _ => break, // no implicit space-separation; require ; or newline
                    }
                }
                Some(Expr::List(items))
            }
            Token::Pop => {
                self.next();
                Some(Expr::StackTop)
            }
            Token::Identifier(name) => {
                let start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                self.next(); // consume identifier
                let end = self.tokens.get(self.index.saturating_sub(1)).map(|(_, _, e)| *e).unwrap_or(0);
                let ident_span = Span { start, end };
                let ident = Ident { name, span: ident_span };
                
                // Check for dot access: obj.field (becomes Path)
                if let Some(&Token::Dot) = self.peek() {
                    self.next(); // consume '.'
                    let field_start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
                    let field_name = self.parse_identifier_string()?;
                    let field_end = self.tokens.get(self.index.saturating_sub(1)).map(|(_, _, e)| *e).unwrap_or(0);
                    let field_ident = Ident { name: field_name, span: Span { start: field_start, end: field_end } };
                    return Some(Expr::Path(vec![ident, field_ident]));
                }
                
                Some(Expr::Variable(ident))
            }
            Token::Float(n) => {
                self.next();
                Some(Expr::Literal(Literal::Number(n)))
            }
            Token::Integer(n) => {
                self.next();
                Some(Expr::Literal(Literal::Number(n as f64)))
            }
            Token::String(s) => {
                self.next();
                Some(Expr::Literal(Literal::String(s)))
            }
            _ => None,
        }
    }

    /// Parse `fun params -> body end` and return a (possibly curried) Lambda expression.
    /// Assumes `fun` token has already been consumed.
    fn parse_fun_expr(&mut self) -> Option<Expr> {
        let param_idents: Vec<_> = std::iter::from_fn(|| {
            if matches!(self.peek(), Some(&Token::Arrow)) {
                return None;
            }
            let name_str = self.parse_identifier_string()?;
            let span = self.get_current_span();
            Some(Ident { name: name_str, span })
        })
        .collect();
        self.expect(Token::Arrow).ok()?;
        self.skip_newlines();

        let body_start = self.tokens.get(self.index).map(|(_, s, _)| *s).unwrap_or(0);
        let body_expr = if matches!(self.peek(), Some(&Token::LeftBrace)) {
            self.next();
            let mut block_items = Vec::new();
            self.skip_separators();
            while !matches!(self.peek(), Some(&Token::RightBrace)) {
                if self.peek().is_none() { break; }
                if let Some(item) = self.parse_item() {
                    block_items.push(item);
                } else {
                    break;
                }
                self.skip_separators();
            }
            self.expect(Token::RightBrace).ok()?;
            if block_items.is_empty() {
                Expr::Literal(Literal::Unit)
            } else if block_items.len() == 1 {
                match &block_items[0] {
                    Item::Expr(e) => e.node.clone(),
                    _ => Expr::Block(Block { items: block_items }),
                }
            } else {
                Expr::Block(Block { items: block_items })
            }
        } else {
            let mut block_items = Vec::new();
            self.skip_separators();
            while !matches!(self.peek(), Some(&Token::End)) {
                if let Some(item) = self.parse_item() {
                    block_items.push(item);
                } else {
                    break;
                }
                self.skip_separators();
            }
            if block_items.is_empty() {
                Expr::Literal(Literal::Unit)
            } else if block_items.len() == 1 {
                match &block_items[0] {
                    Item::Expr(e) => e.node.clone(),
                    _ => Expr::Block(Block { items: block_items }),
                }
            } else {
                Expr::Block(Block { items: block_items })
            }
        };
        self.expect(Token::End).ok()?;

        let body_span = Span { start: body_start, end: self.get_current_span().end };
        if !param_idents.is_empty() {
            let mut lambda_expr = body_expr;
            for param in param_idents.iter().rev() {
                lambda_expr = Expr::Lambda(param.clone(), Box::new(S { node: lambda_expr, span: body_span }));
            }
            Some(lambda_expr)
        } else {
            let unit_param = Ident { name: "_".to_string(), span: body_span };
            Some(Expr::Lambda(unit_param, Box::new(S { node: body_expr, span: body_span })))
        }
    }

    fn parse_identifier_string(&mut self) -> Option<String> {
        match self.next()? {
            Token::Identifier(name) => Some(name),
            _ => None,
        }
    }

    #[allow(dead_code)]
    fn parse_string(&mut self) -> Option<String> {
        match self.next()? {
            Token::String(s) => Some(s),
            _ => None,
        }
    }
}

// Display implementations are now in evaluator.rs for the AST types

pub fn parse(input: &str) -> Result<Program, Vec<ParseError>> {
    let mut parser = Parser::new(input);
    let program = parser.parse_module();

    if parser.errors.is_empty() {
        Ok(program)
    } else {
        Err(parser.errors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_simple_let() {
        let input = "let x = 42";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();
        assert_eq!(program.items.len(), 1);
    }

    #[test]
    fn test_parse_function_single_param() {
        let input = "let f = fun x -> x end";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();
        assert_eq!(program.items.len(), 1);

        // Check that it's a let binding
        if let Item::Let(binding) = &program.items[0] {
            // Check that value is a lambda
            if let Expr::Lambda(param, body) = &binding.node.value.node {
                assert_eq!(param.name, "x");
                // Body should be Variable(x)
                if let Expr::Variable(var) = &body.node {
                    assert_eq!(var.name, "x");
                } else {
                    panic!("Expected body to be Variable, got {:?}", body.node);
                }
            } else {
                panic!("Expected Lambda expression");
            }
        } else {
            panic!("Expected Let item");
        }
    }

    #[test]
    fn test_parse_function_multi_param() {
        let input = "let add = fun x y -> x end";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        // Should parse as: Lambda(x, Lambda(y, Variable(x)))
        if let Item::Let(binding) = &program.items[0] {
            if let Expr::Lambda(param1, body1) = &binding.node.value.node {
                assert_eq!(param1.name, "x");
                // body1 should be Lambda(y, ...)
                if let Expr::Lambda(param2, body2) = &body1.node {
                    assert_eq!(param2.name, "y");
                    // body2 should be Variable(x)
                    if let Expr::Variable(var) = &body2.node {
                        assert_eq!(var.name, "x");
                    } else {
                        panic!("Expected Variable(x), got {:?}", body2.node);
                    }
                } else {
                    panic!("Expected Lambda(y, ...), got {:?}", body1.node);
                }
            } else {
                panic!("Expected Lambda(x, ...)");
            }
        }
    }

    #[test]
    fn test_parse_function_application() {
        let input = "let result = f 10";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        if let Item::Let(binding) = &program.items[0] {
            // Value should be Apply(f, 10)
            if let Expr::Apply(func, arg) = &binding.node.value.node {
                if let Expr::Variable(var) = &func.node {
                    assert_eq!(var.name, "f");
                }
                if let Expr::Literal(Literal::Number(n)) = &arg.node {
                    assert_eq!(*n, 10.0);
                }
            } else {
                panic!("Expected Apply expression");
            }
        }
    }

    #[test]
    fn test_parse_nested_application() {
        let input = "let result = f 10 20";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        // Should parse as Apply(Apply(f, 10), 20)
        if let Item::Let(binding) = &program.items[0] {
            if let Expr::Apply(outer_func, arg2) = &binding.node.value.node {
                // outer_func should be Apply(f, 10)
                if let Expr::Apply(inner_func, arg1) = &outer_func.node {
                    if let Expr::Variable(var) = &inner_func.node {
                        assert_eq!(var.name, "f");
                    }
                    if let Expr::Literal(Literal::Number(n)) = &arg1.node {
                        assert_eq!(*n, 10.0);
                    }
                }
                if let Expr::Literal(Literal::Number(n)) = &arg2.node {
                    assert_eq!(*n, 20.0);
                }
            }
        }
    }

    #[test]
    fn test_parse_stack_top() {
        let input = "let x = pop";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        if let Item::Let(binding) = &program.items[0] {
            if let Expr::StackTop = &binding.node.value.node {
                // Success
            } else {
                panic!("Expected StackTop expression");
            }
        }
    }

    #[test]
    fn test_parse_binary_ops() {
        let input = "let result = x + y";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        if let Item::Let(binding) = &program.items[0] {
            if let Expr::Infix { lhs, rhs, op } = &binding.node.value.node {
                assert!(matches!(op, InfixOp::Add));
                if let Expr::Variable(var) = &lhs.node {
                    assert_eq!(var.name, "x");
                }
                if let Expr::Variable(var) = &rhs.node {
                    assert_eq!(var.name, "y");
                }
            } else {
                panic!("Expected Infix expression");
            }
        }
    }

    #[test]
    fn test_unary_negation_vs_subtraction() {
        // Unary negation: -x becomes Infix(Sub, 0, x)
        let program = parse("let a = -x").unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!() };
        let Expr::Infix { lhs, rhs, op } = &binding.node.value.node else {
            panic!("Expected Infix for unary negation, got {:?}", binding.node.value.node);
        };
        assert!(matches!(op, InfixOp::Sub));
        assert!(matches!(lhs.node, Expr::Literal(Literal::Number(n)) if n == 0.0));
        assert!(matches!(&rhs.node, Expr::Variable(v) if v.name == "x"));

        // Binary subtraction: a - b
        let program = parse("let r = a - b").unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!() };
        let Expr::Infix { lhs, rhs, op } = &binding.node.value.node else {
            panic!("Expected Infix for subtraction, got {:?}", binding.node.value.node);
        };
        assert!(matches!(op, InfixOp::Sub));
        assert!(matches!(&lhs.node, Expr::Variable(v) if v.name == "a"));
        assert!(matches!(&rhs.node, Expr::Variable(v) if v.name == "b"));

        // Mixed: a + -b  →  Add(a, Sub(0, b))
        let program = parse("let r = a + -b").unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!() };
        let Expr::Infix { lhs, rhs, op } = &binding.node.value.node else {
            panic!("Expected outer Infix, got {:?}", binding.node.value.node);
        };
        assert!(matches!(op, InfixOp::Add));
        assert!(matches!(&lhs.node, Expr::Variable(v) if v.name == "a"));
        let Expr::Infix { lhs: inner_lhs, rhs: inner_rhs, op: inner_op } = &rhs.node else {
            panic!("Expected inner negation Infix, got {:?}", rhs.node);
        };
        assert!(matches!(inner_op, InfixOp::Sub));
        assert!(matches!(inner_lhs.node, Expr::Literal(Literal::Number(n)) if n == 0.0));
        assert!(matches!(&inner_rhs.node, Expr::Variable(v) if v.name == "b"));
    }

    #[test]
    fn test_mul_binds_tighter_than_add() {
        // a + b * c  should parse as  Add(a, Mul(b, c))
        let program = parse("let r = a + b * c").unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!() };
        let Expr::Infix { lhs, rhs, op } = &binding.node.value.node else {
            panic!("Expected Infix, got {:?}", binding.node.value.node);
        };
        assert!(matches!(op, InfixOp::Add));
        assert!(matches!(&lhs.node, Expr::Variable(v) if v.name == "a"));
        // rhs should be Mul(b, c)
        let Expr::Infix { lhs: mul_lhs, rhs: mul_rhs, op: mul_op } = &rhs.node else {
            panic!("Expected Mul infix on rhs, got {:?}", rhs.node);
        };
        assert!(matches!(mul_op, InfixOp::Mul));
        assert!(matches!(&mul_lhs.node, Expr::Variable(v) if v.name == "b"));
        assert!(matches!(&mul_rhs.node, Expr::Variable(v) if v.name == "c"));

        // a * b + c  should parse as  Add(Mul(a, b), c)
        let program = parse("let r = a * b + c").unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!() };
        let Expr::Infix { lhs, rhs, op } = &binding.node.value.node else {
            panic!("Expected Infix, got {:?}", binding.node.value.node);
        };
        assert!(matches!(op, InfixOp::Add));
        assert!(matches!(&rhs.node, Expr::Variable(v) if v.name == "c"));
        let Expr::Infix { lhs: mul_lhs, rhs: mul_rhs, op: mul_op } = &lhs.node else {
            panic!("Expected Mul infix on lhs, got {:?}", lhs.node);
        };
        assert!(matches!(mul_op, InfixOp::Mul));
        assert!(matches!(&mul_lhs.node, Expr::Variable(v) if v.name == "a"));
        assert!(matches!(&mul_rhs.node, Expr::Variable(v) if v.name == "b"));

        // a + b * c + d  should parse as  Add(Add(a, Mul(b, c)), d)
        let program = parse("let r = a + b * c + d").unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!() };
        let Expr::Infix { lhs, rhs, op } = &binding.node.value.node else {
            panic!("Expected outer Add, got {:?}", binding.node.value.node);
        };
        assert!(matches!(op, InfixOp::Add));
        assert!(matches!(&rhs.node, Expr::Variable(v) if v.name == "d"));
        let Expr::Infix { lhs: inner_lhs, rhs: inner_rhs, op: inner_op } = &lhs.node else {
            panic!("Expected inner Add, got {:?}", lhs.node);
        };
        assert!(matches!(inner_op, InfixOp::Add));
        assert!(matches!(&inner_lhs.node, Expr::Variable(v) if v.name == "a"));
        let Expr::Infix { op: mul_op, .. } = &inner_rhs.node else {
            panic!("Expected Mul, got {:?}", inner_rhs.node);
        };
        assert!(matches!(mul_op, InfixOp::Mul));
    }

    #[test]
    fn test_arithmetic_precedence_eval() {
        // End-to-end: 1 + 2 * 3 should equal 7, not 9
        let source = "let r = 1 + 2 * 3";
        let program = parse(source).unwrap();
        let _sections = crate::evaluator::eval_to_sections(&program).unwrap();
        // Check with printfn: 10 - 2 * 3 = 4
        let source = "let r = 10 - 2 * 3\nprintfn r";
        let program = parse(source).unwrap();
        let sections = crate::evaluator::eval_to_sections(&program).unwrap();
        if let crate::output::OutputSection::Text { content, .. } = &sections[0] {
            let val: f64 = content.parse().unwrap();
            assert!((val - 4.0).abs() < 1e-9, "10 - 2 * 3 should be 4, got {val}");
        } else {
            panic!("Expected Text section");
        }
    }

    #[test]
    fn test_parse_question_mark_sugar() {
        // Test that ? is syntactic sugar for unknown ()
        let input = "let x = ?";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        if let Item::Let(binding) = &program.items[0] {
            // Should be Apply(unknown, ())
            if let Expr::Apply(func, arg) = &binding.node.value.node {
                // func should be Variable("unknown")
                if let Expr::Variable(var) = &func.node {
                    assert_eq!(var.name, "unknown");
                } else {
                    panic!("Expected Variable(unknown), got {:?}", func.node);
                }
                // arg should be Unit
                if let Expr::Literal(Literal::Unit) = &arg.node {
                    // Success
                } else {
                    panic!("Expected Unit literal, got {:?}", arg.node);
                }
            } else {
                panic!("Expected Apply expression, got {:?}", binding.node.value.node);
            }
        } else {
            panic!("Expected Let item");
        }
    }

    #[test]
    fn test_parse_question_mark_in_application() {
        // Test that ? works in function applications: rx ? origin
        let input = "let result = rx ? origin";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        if let Item::Let(binding) = &program.items[0] {
            // Should be Apply(Apply(rx, unknown()), origin)
            if let Expr::Apply(outer_func, origin_arg) = &binding.node.value.node {
                // outer_func should be Apply(rx, unknown())
                if let Expr::Apply(ax_func, unknown_arg) = &outer_func.node {
                    // rx_func should be Variable("rx")
                    if let Expr::Variable(var) = &ax_func.node {
                        assert_eq!(var.name, "rx");
                    } else {
                        panic!("Expected Variable(rx)");
                    }
                    // unknown_arg should be Apply(unknown, ())
                    if let Expr::Apply(unknown_var, unit) = &unknown_arg.node {
                        if let Expr::Variable(var) = &unknown_var.node {
                            assert_eq!(var.name, "unknown");
                        }
                    } else {
                        panic!("Expected Apply(unknown, ())");
                    }
                } else {
                    panic!("Expected Apply(rx, ?)");
                }
            } else {
                panic!("Expected Apply expression");
            }
        }
    }

    #[test]
    fn test_parse_question_mark_with_expr() {
        // ?PI (no space) should parse as unknown(PI)
        let input = "let x = ?PI";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        if let Item::Let(binding) = &program.items[0] {
            if let Expr::Apply(func, arg) = &binding.node.value.node {
                if let Expr::Variable(var) = &func.node {
                    assert_eq!(var.name, "unknown");
                } else {
                    panic!("Expected Variable(unknown)");
                }
                if let Expr::Variable(var) = &arg.node {
                    assert_eq!(var.name, "PI");
                } else {
                    panic!("Expected Variable(PI), got {:?}", arg.node);
                }
            } else {
                panic!("Expected Apply expression");
            }
        }

        // ?(PI/2) should parse as unknown(PI/2)
        let input2 = "let x = ?(PI/2)";
        let result2 = parse(input2);
        assert!(result2.is_ok());
        let program2 = result2.unwrap();

        if let Item::Let(binding) = &program2.items[0] {
            if let Expr::Apply(func, arg) = &binding.node.value.node {
                if let Expr::Variable(var) = &func.node {
                    assert_eq!(var.name, "unknown");
                }
                // arg should be Infix(PI / 2)
                if let Expr::Infix { op: InfixOp::Div, .. } = &arg.node {
                    // Success
                } else {
                    panic!("Expected Infix(PI / 2), got {:?}", arg.node);
                }
            }
        }
    }

    #[test]
    fn test_parse_list_literal() {
        let input = "let xs = [1; 2; 3]";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        let Item::Let(binding) = &program.items[0] else {
            panic!("Expected Let item");
        };
        match &binding.node.value.node {
            Expr::List(items) => assert_eq!(items.len(), 3),
            other => panic!("Expected List, got {:?}", other),
        }
    }

    #[test]
    fn test_parse_tuple_literal() {
        let input = "let p = (1, 2)";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        let Item::Let(binding) = &program.items[0] else {
            panic!("Expected Let item");
        };
        match &binding.node.value.node {
            Expr::Tuple(items) => assert_eq!(items.len(), 2),
            other => panic!("Expected Tuple, got {:?}", other),
        }
    }

    #[test]
    fn test_paren_grouping_not_tuple() {
        let input = "let x = (1)";
        let result = parse(input);
        assert!(result.is_ok());
        let program = result.unwrap();

        let Item::Let(binding) = &program.items[0] else {
            panic!("Expected Let item");
        };
        match &binding.node.value.node {
            Expr::Literal(Literal::Number(n)) => assert!((*n - 1.0).abs() < 1e-9),
            other => panic!("Expected grouped literal, got {:?}", other),
        }
    }

    #[test]
    fn test_operator_as_function_star() {
        // (*) should parse as Variable("*")
        let input = "let f = (*)";
        let program = parse(input).unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!("Expected Let") };
        match &binding.node.value.node {
            Expr::Variable(v) => assert_eq!(v.name, "*"),
            other => panic!("Expected Variable(*), got {:?}", other),
        }
    }

    #[test]
    fn test_operator_as_function_all_ops() {
        for (input, expected) in [("(+)", "+"), ("(-)", "-"), ("(*)", "*"), ("(/)", "/")] {
            let src = format!("let f = {}", input);
            let program = parse(&src).unwrap();
            let Item::Let(binding) = &program.items[0] else { panic!("Expected Let") };
            match &binding.node.value.node {
                Expr::Variable(v) => assert_eq!(v.name, expected, "for input {}", input),
                other => panic!("Expected Variable({}), got {:?}", expected, other),
            }
        }
    }

    #[test]
    fn test_paren_minus_expr_not_operator() {
        // (-x) should still parse as grouped negation, not operator-as-function
        let input = "let a = (-x)";
        let program = parse(input).unwrap();
        let Item::Let(binding) = &program.items[0] else { panic!("Expected Let") };
        // Should be Infix(Sub, 0, Variable(x)) — not Variable("-")
        match &binding.node.value.node {
            Expr::Infix { op, .. } => assert!(matches!(op, InfixOp::Sub)),
            other => panic!("Expected negation Infix, got {:?}", other),
        }
    }
}
