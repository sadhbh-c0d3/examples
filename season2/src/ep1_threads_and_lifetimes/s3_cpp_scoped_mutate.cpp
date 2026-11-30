#include <cstdio>
#include <cassert>
#include <algorithm>
#include <thread>
#include <mutex>
#include <string>
#include <print>

struct Foo
{
    std::string val;
};

std::string foo_bad()
{
    Foo foo{"10"};
    {
        auto h = std::jthread([&]()
                              { foo.val += "2"; });
        foo.val = "103";
    }
    return foo.val;
}

std::string foo()
{
    Foo foo{"10"};
    {
        foo.val += "1";
        std::jthread([&]()
                     { foo.val += "2"; });
    }
    foo.val += "3";
    return foo.val;
}

std::string bar_bad()
{
    Foo foo{"10"};
    {
        foo.val += "1";
        auto h1 = std::jthread([foo = std::move(foo)]() mutable
                               { foo.val += "2"; });
        auto h2 = std::jthread([foo = std::move(foo)]() mutable
                               { foo.val += "3"; });
        foo.val += "4";
    }
    foo.val += "5";
    return foo.val;
}

std::string bar()
{
    Foo foo{"10"};
    {
        foo.val += "1";

        std::mutex m;
        auto h1 = std::jthread([&m, &foo]() mutable
                               {
                                std::scoped_lock lk{m};
                                foo.val += "2"; });
        auto h2 = std::jthread([&m, &foo]() mutable
                               {
                                std::scoped_lock lk{m};
                                foo.val += "3"; });
        {
            std::scoped_lock lk{m};
            foo.val += "4";
        }
    }
    foo.val += "5";
    return foo.val;
}

void test_foo()
{
    // Race condition - two threads modify value concurrently
    auto res_bad = foo_bad();
    
    // Correct - value on local stack is modified before thread starts, in the thread, and after thread exists
    auto res = foo();

    std::print(stdout, "foo(bad): res_bad={}\n", res_bad);
    std::print(stdout, "foo: res={}\n", res);

    assert(res == "10123");
}

void test_bar()
{
    // Race condition - three threads modify value concurrently
    auto res_bad = bar_bad();

    // Correct - value on local stack is safely modified under lock by current thread and two other threads
    auto res = bar();

    std::print(stdout, "bar(bad): res_bad={}\n", res_bad);
    std::print(stdout, "bar: res={}\n", res);

    std::ranges::sort(res);
    assert(res == "0112345");
}

int main()
{
    test_foo();
    test_bar();
    return 0;
}