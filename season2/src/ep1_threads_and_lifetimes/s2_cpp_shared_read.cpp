#include <cstdio>
#include <thread>
#include <chrono>
#include <string>
#include <print>

void context_switch()
{
    using namespace std::chrono_literals;
    std::this_thread::sleep_for(50ms);
}

struct Foo
{
    std::string val;
};

__attribute__((noinline)) std::thread foo()
{
    Foo foo{"10"};
    return std::thread(
        [&]()
        {
            context_switch();
            std::print(stdout, "foo[1]: val={}\n", foo.val);
        });
}

__attribute__((noinline)) void bar_bad()
{
    Foo foo{"10"};
    {
        std::jthread(
            [v = std::move(foo.val)]()
            {
                std::print(stdout, "bar[1]: v={}\n", v);
            });
    }
    std::print(stdout, "bar[0]: foo.val={}\n", foo.val);
}

__attribute__((noinline)) void bar()
{
    Foo foo{"10"};
    {
        std::jthread(
            [&]()
            {
                std::print(stdout, "bar[1]: v={}\n", foo.val);
            });
    }
    std::print(stdout, "bar[0]: foo.val={}\n", foo.val);
}

__attribute__((noinline)) void baz_bad()
{
    Foo foo{"10"};

    auto h1 = std::jthread([f = std::move(foo)]()
                           { std::print(stdout, "baz[1]: val={}\n", f.val + "1"); });

    auto h2 = std::jthread([=]()
                           {
            context_switch();
        std::print(stdout, "baz[2]: val={}\n", foo.val + "2"); });
}

__attribute__((noinline)) void baz()
{
    Foo foo{"10"};

    auto h1 = std::jthread([&]()
                           { std::print(stdout, "baz[1]: val={}\n", foo.val + "1"); });

    auto h2 = std::jthread([&]()
                           {
            context_switch();
        std::print(stdout, "baz[2]: val={}\n", foo.val + "2"); });
}

__attribute__((noinline)) std::array<std::string, 4> baf_bad()
{
    Foo foo{"10"};
    std::array<std::string, 4> res;
    std::array<std::jthread, 4> threads;
    for (size_t i = 0; i != res.size(); ++i)
    {
        threads[i] = std::jthread([&res, v = std::move(foo.val), i]()
                                  { res[i] = v + std::to_string(i); });
    }
    return res;
}

__attribute__((noinline)) std::array<std::string, 4> baf()
{
    Foo foo{"10"};
    std::array<std::string, 4> res;
    std::array<std::jthread, 4> threads;
    for (size_t i = 0; i != res.size(); ++i)
    {
        auto &v = foo.val;
        threads[i] = std::jthread([&res, &v, i]()
                                  { res[i] = v + std::to_string(i); });
    }
    return res;
}

void test_foo()
{
    // Bad - thread reads a value from a stack frame that is gone
    auto h = foo();
    h.join();
}

void test_bar()
{
    // Bad - main thread reads local value that was moved into thread
    bar_bad();
    
    // Good - scoped thread reads value from local stack before frame is gone
    bar();
}

void test_baz()
{
    // Bad - second thread reads value that was moved to first thread
    baz_bad();

    // Good - two scoped threads read value from local stack before frame is gone
    baz();
}

void test_baf_bad()
{
    // Bad - scoped threads read same local value moved multiple times to threads
    auto res = baf_bad();
    for (size_t i = 0; i != res.size(); ++i)
    {
        std::print(stdout, "baf: res[{}]={}\n", i, res[i]);
    }
}

void test_baf()
{
    // Good - scoped threads read reference to same value on stack before frame is gone
    auto res = baf();

    for (size_t i = 0; i != res.size(); ++i)
    {
        std::print(stdout, "baf: res[{}]={}\n", i, res[i]);
    }
}

int main()
{
    test_foo();
    test_bar();
    test_baz();
    test_baf_bad();
    test_baf();

    return 0;
}