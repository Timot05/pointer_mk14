
// AST definition
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Span { pub start: usize, pub end: usize }

#[derive(Clone, Debug)]
pub struct S<T> { pub node: T, pub span: Span }

#[derive(Clone, Debug)]
pub struct Ident { pub name: String, pub span: Span }

#[derive(Clone, Debug)]
pub struct Program { pub items: Vec<Item> }

#[derive(Clone, Debug)]
pub enum Item {
    Let(S<LetBinding>),
    Expr(S<Expr>),
}

#[derive(Clone, Debug)]
pub enum Expr {
    Literal(Literal),
    Variable(Ident),
    Path(Vec<Ident>),
    StackTop,
    Lambda(Ident, Box<S<Expr>>), // unnary lambda
    Apply(Box<S<Expr>>, Box<S<Expr>>), // unary application
    Block(Block),
    Infix { lhs: Box<S<Expr>>, rhs: Box<S<Expr>>, op: InfixOp },
}

#[derive(Clone, Debug)]
pub enum Literal {
    Number(f64),
    String(String),
    Unit,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InfixOp { Add, Sub, Mul, Div }

#[derive(Clone, Debug)]
pub struct LetBinding { pub name: Ident, pub value: S<Expr> }

pub type Block = Program;