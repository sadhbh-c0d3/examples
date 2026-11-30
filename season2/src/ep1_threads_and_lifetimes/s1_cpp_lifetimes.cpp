#include <cassert>
#include <stdio.h>

__attribute__((noinline)) int &foo(int x) {
    // From C++23 standard onwards this won't compile.
    // "Error: initial value of reference to non-const must be an lvalue"
    int val = x;
    return val;
}

struct Bar {
    int val;
};

__attribute__((noinline)) int &bar(Bar &bar) { return bar.val; }

struct Baz {
    int &val;
};

__attribute__((noinline)) Baz baz(Bar &bar) {
    Baz b{bar.val};
    return b;
}

void test_foo() {
    // Bad - undefined behaviour: function returns a reference to local value
    auto &v = foo(10);
    auto &w = foo(11);

    printf("foo: v=%d @ %p, w=%d @ %p\n", v, &v, w, &w);
    // UB: yet, second call to foo() would reuse frame of the first call
    assert(&v == &w);
}

void test_bar() {
    // Good - function returns a reference to a field in a local struct
    Bar b{10};
    Bar c{11};
    auto &v = bar(b);
    auto &w = bar(c);

    printf("bar: v=%d @ %p, w=%d @ %p\n", v, &v, w, &w);
    assert(v == 10);
    assert(w == 11);
}

void test_baz() {
    // Good - function returns a struct holding a reference to a field in local
    // struct
    Bar b{10};
    Bar c{11};
    auto z = baz(b);
    auto x = baz(c);

    printf("baz: v=%d @ %p, w=%d @ %p\n", z.val, &z.val, x.val, &x.val);
    assert(z.val == 10);
    assert(x.val == 11);
}

int main() {
    test_foo();
    test_bar();
    test_baz();
}