#include "static_helper.h"
#include "parser.h"
#include "geometry/bezier_functions.h"
#include "model_checking/mc_types.h"
#include "model_checking/mc_workflow.h"
#include "testing/test_functions.h"
#include "vfmacro/script.h"
#include <gtest/gtest.h>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <sstream>
#if defined(__linux__)
#include <unistd.h>
#endif

namespace fs = std::filesystem;

// 64-bit FNV-1a hash, used to detect unexpected changes in generated artifacts.
static uint64_t fnv1a64(const std::string& s) {
    uint64_t h{ 0xcbf29ce484222325ULL };
    for (const unsigned char c : s) {
        h ^= c;
        h *= 0x100000001b3ULL;
    }
    return h;
}

#if (defined(__x86_64__) || defined(_M_X64)) && !defined(__ILP32__)
constexpr bool expect_native_jit = true;
#else
constexpr bool expect_native_jit = false;
#endif

TEST(FormulaJit, ReusesCodeWithLiveVariablesAndResetsBindings) {
    using namespace vfm;
    auto data = std::make_shared<DataPack>();
    auto other = std::make_shared<DataPack>();
    data->addOrSetSingleVal("x", 4);
    other->addOrSetSingleVal("x", 9);
    auto formula = MathStruct::parseMathStruct("sqrt(x) + (x * 2)");
    auto reference = formula->copy();
    formula->createAssembly(data);
    ASSERT_EQ(formula->isAssemblyCreated(), expect_native_jit);
    EXPECT_FLOAT_EQ(formula->eval(data), reference->eval(data));
    data->addOrSetSingleVal("x", 16);
    EXPECT_FLOAT_EQ(formula->eval(data), 36);
    EXPECT_FLOAT_EQ(formula->eval(other), 21);
    formula->createAssembly(other, nullptr, true);
    other->addOrSetSingleVal("x", 25);
    EXPECT_FLOAT_EQ(formula->eval(other), 55);
    formula->resetAssembly();
    EXPECT_FALSE(formula->isAssemblyCreated());
    EXPECT_FLOAT_EQ(formula->eval(data), 36);
}

TEST(FormulaJit, CompilesLoopOperandsWithoutRunningSideEffects) {
    using namespace vfm;
    auto data = std::make_shared<DataPack>();
    data->addOrSetSingleVal("x", 0);
    auto condition = _sm(_var("x"), _val(3));
    auto assignment = _set("x", _plus(_var("x"), _val(1)));
    auto loop = _while(condition, assignment);
    loop->createAssembly(data);
    EXPECT_FALSE(loop->isAssemblyCreated());
    EXPECT_FLOAT_EQ(data->getSingleVal("x"), 0);
    EXPECT_EQ(condition->isAssemblyCreated(), expect_native_jit);
    EXPECT_EQ(assignment->isAssemblyCreated(), expect_native_jit);
    loop->eval(data);
    EXPECT_FLOAT_EQ(data->getSingleVal("x"), 3);
    loop->resetAssembly();
    EXPECT_FALSE(condition->isAssemblyCreated());
    EXPECT_FALSE(assignment->isAssemblyCreated());
}

TEST(FormulaJit, NestedHeapReadsMatchInterpretedRecursion) {
    using namespace vfm;
    auto data = std::make_shared<DataPack>();
    const int array = data->reserveHeap(1);
    const int row = data->reserveHeap(2);
    const int indices = data->reserveHeap(2);
    data->setHeapLocation(array, row);
    data->setHeapLocation(row + 1, 42);
    data->setHeapLocation(indices, 0);
    data->setHeapLocation(indices + 1, 1);
    auto nested = _Get(_Get(_val(array), _val(0)), _Get(_val(indices), _val(1)));
    auto recursive = SingletonFormulaParser::getInstance()->termFactory("Getk", {_val(array), _val(indices), _val(2)});
    nested->createAssembly(data);
    recursive->createAssembly(data);
    EXPECT_EQ(nested->isAssemblyCreated(), expect_native_jit);
    EXPECT_FALSE(recursive->isAssemblyCreated());
    EXPECT_FLOAT_EQ(recursive->eval(data), 42);
    EXPECT_FLOAT_EQ(nested->eval(data), 42);
    data->setHeapLocation(row + 1, 17);
    EXPECT_FLOAT_EQ(nested->eval(data), 17);
    data->setHeapLocation(row, 23);
    data->setHeapLocation(indices + 1, 0);
    EXPECT_FLOAT_EQ(nested->eval(data), 23);
}

#ifndef DISALLOW_EXTERNAL_ASSOCIATIONS
TEST(FormulaJit, ReadsLiveArraysAndExternalValues) {
    using namespace vfm;
    bool enabled = true;
    char offset = -3;
    float index = 1;
    auto data = std::make_shared<DataPack>();
    data->associateSingleValWithExternalBool("enabled", &enabled);
    data->associateSingleValWithExternalChar("offset", &offset);
    data->associateSingleValWithExternalFloat("index", &index);
    data->addArrayAndOrSetArrayVal(".samples", 1, 12.5f, ArrayMode::floats);
    auto value = _plus(_arr(".samples", _var("index")), _var("offset"));
    auto formula = _plus(_arrlen(".samples"), _mult(_var("enabled"), value));
    auto reference = formula->copy();
    formula->createAssembly(data);
    ASSERT_EQ(formula->isAssemblyCreated(), expect_native_jit);
    EXPECT_FLOAT_EQ(formula->eval(data), reference->eval(data));
    data->addArrayAndOrSetArrayVal(".samples", 10000, 1.5f);
    index = 10000;
    offset = 2;
    EXPECT_FLOAT_EQ(formula->eval(data), reference->eval(data));
    index = -1;
    EXPECT_FLOAT_EQ(formula->eval(data), reference->eval(data));
    enabled = false;
    EXPECT_FLOAT_EQ(formula->eval(data), reference->eval(data));
}
#endif

TEST(FormulaJit, MatchesInterpreterForCompoundsAndFloatingPointEdges) {
    using namespace vfm;
    auto data = std::make_shared<DataPack>();
    data->addOrSetSingleVal("x", 4);
    for (auto formula : {_not(_gr(_var("x"), _val(0))), _mod(_var("x"), _val(0.3f)),
                         _rsqrt(_var("x")), _and(_val(0), _var("x")), _or(_var("x"), _val(1)),
                         _eq(_var("x"), _val(4)), _neq(_val(0), _var("x")),
                         _pow(_var("x"), _val(0.5f)), _pow(_val(2), _var("x")), _ln(_var("x")),
                         _sin(_var("x")), _cos(_var("x")), _tan(_var("x")), _asin(_div(_var("x"), _val(8))),
                         _acos(_var("x")), _atan(_var("x"))}) {
        auto reference = formula->copy();
        formula->createAssembly(data);
        ASSERT_EQ(formula->isAssemblyCreated(), expect_native_jit) << formula->serialize();
        for (float x : {4.0f, -2.5f, 0.0f, std::numeric_limits<float>::quiet_NaN()}) {
            data->addOrSetSingleVal("x", x);
            const float expected = reference->eval(data);
            const float actual = formula->eval(data);
            if (std::isnan(expected)) EXPECT_TRUE(std::isnan(actual));
            else EXPECT_FLOAT_EQ(actual, expected);
        }
    }
}

TEST(FormulaJit, SideEffectsMatchInterpreter) {
    using namespace vfm;
    auto parser = SingletonFormulaParser::getInstance();
    const auto make_data = [] {
        auto data = std::make_shared<DataPack>();
        data->addOrSetSingleVal("x", 3);
        data->addOrSetSingleVal("y", 0);
        return data;
    };
    // Operands run left to right, "%" runs its divisor first, and compound arguments run once.
    for (const std::string text : {"set(@x, 2) ** x", "set(@x, 2) % set(@x, 5)", "square(set(@y, y + 1))",
                                   "@y = malloc(2); Set(y, 1, x * 2); Get(y, 1) + free(2)"}) {
        auto interpreted_data = make_data();
        auto compiled_data = make_data();
        const auto initial_heap_size = compiled_data->getUsedHeapSize();
        auto interpreted = MathStruct::parseMathStruct(text, parser);
        auto compiled = interpreted->copy();
        compiled->createAssembly(compiled_data, parser);
        ASSERT_EQ(compiled->isAssemblyCreated(), expect_native_jit) << text;
        for (int i = 0; i < 2; ++i) {
            EXPECT_FLOAT_EQ(compiled->eval(compiled_data, parser), interpreted->eval(interpreted_data, parser)) << text;
            EXPECT_EQ(compiled_data->getUsedHeapSize(), initial_heap_size) << text;
            EXPECT_EQ(compiled_data->getVfmMemory(), interpreted_data->getVfmMemory()) << text;
        }
    }
}

TEST(FormulaJit, PrintsHeapAndNumericValuesInOrder) {
    using namespace vfm;
    auto data = std::make_shared<DataPack>();
    const int address = data->reserveHeap(2);
    data->setHeapLocation(address, 'O');
    data->setHeapLocation(address + 1, 'K');
    const float begin = static_cast<float>(address);
    auto formula = _plus(_print(_val(begin), _val(2)), _print(_val(7), _val(-1)));
    formula->createAssembly(data);
    ASSERT_EQ(formula->isAssemblyCreated(), expect_native_jit);

    float result = 0;
    testing::internal::CaptureStdout();
    EXPECT_NO_THROW(result = formula->eval(data));
    const auto output = testing::internal::GetCapturedStdout();
    EXPECT_EQ(output, "OK7");
    EXPECT_FLOAT_EQ(result, begin + 7);
}

TEST(FormulaJit, SuppressedSideEffectsAreNotWritten) {
    using namespace vfm;
    auto parser = SingletonFormulaParser::getInstance();
    auto data = std::make_shared<DataPack>();
    data->addOrSetSingleVal("x", 1);
    auto formula = MathStruct::parseMathStruct("set(@x, x + 1)", parser);
    formula->createAssembly(data, parser);
    ASSERT_EQ(formula->isAssemblyCreated(), expect_native_jit);
    EXPECT_FLOAT_EQ(formula->eval(data, parser, true), 2);
    EXPECT_FLOAT_EQ(data->getSingleVal("x"), 1);
    EXPECT_FLOAT_EQ(formula->eval(data, parser), 2);
    EXPECT_FLOAT_EQ(data->getSingleVal("x"), 2);
}

TEST(FormulaJit, HelperExceptionsStopTheFormula) {
    using namespace vfm;
    auto parser = SingletonFormulaParser::getInstance();
    auto data = std::make_shared<DataPack>();
    data->addOrSetSingleVal("x", 0);
    data->addOrSetSingleVal("y", 0);
    data->addOrSetSingleVal("address", -5);
    auto formula = MathStruct::parseMathStruct("set(@x, 1); set(@y, Get(address, 0)); set(@x, 2)", parser);
    formula->createAssembly(data, parser);
    ASSERT_EQ(formula->isAssemblyCreated(), expect_native_jit);
    for (int i = 0; i < 2; ++i) {
        EXPECT_THROW(formula->eval(data, parser), std::out_of_range);
        EXPECT_FLOAT_EQ(data->getSingleVal("x"), 1);
        EXPECT_FLOAT_EQ(data->getSingleVal("y"), 0);
    }
    const int address = data->reserveHeap(1);
    data->setHeapLocation(address, 42);
    data->addOrSetSingleVal("address", static_cast<float>(address));
    EXPECT_FLOAT_EQ(formula->eval(data, parser), 2);
    EXPECT_FLOAT_EQ(data->getSingleVal("y"), 42);
}

// This is the big block of vfm system tests, all executed as one big gtest blob.
// TODO: distribute into own individual tests.
TEST(IntegrationTests, GeneralTerms) { 
    auto results = vfm::test::runTests();

    for (const auto& result : results) {
        ASSERT_TRUE(result.second) << ("Failed: "+result.first);
    }
}

TEST(MortyConfigTests, TaskOverlayIsUsedByTemplateConsumers) {
    const auto folder = fs::temp_directory_path() / ("vfm-task-overlay-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    const auto path = folder / "envmodel_config.tpl.json";
    const std::string source = R"({"#TEMPLATE":{"UCD_EXP_NUM":11,"BMC_CNT":30,"LTL_MODE":false,"UCD_START_SEED":115,"SECTIONS":1}})";
    vfm::StaticHelper::writeTextToFile(source, path);
    vfm::mc::McWorkflow workflow;
    EXPECT_EQ(workflow.getTemplateJSON(path.string()), nlohmann::json::parse(source));
    const auto task_path = folder / "master_templates/task_11.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"BMC_CNT":50,"SECTIONS":4}})", task_path);
    const auto config = workflow.getTemplateJSON(path.string());
    EXPECT_EQ(config["#TEMPLATE"]["BMC_CNT"], 50);
    EXPECT_EQ(config["#TEMPLATE"]["UCD_START_SEED"], 115);
    EXPECT_EQ(config["#TEMPLATE"]["SECTIONS"], 4);
    EXPECT_EQ(workflow.getValueForJSONKeyAsString("BMC_CNT", folder.string(), path.filename().string(), vfm::JSON_TEMPLATE_DENOTER), "50");
    EXPECT_TRUE(workflow.putJSONIntoDataPack(folder.string(), path.filename().string()));
    workflow.preprocessAndRewriteJSONTemplate(folder.string(), path.filename().string(), nullptr);
    const auto expanded = workflow.getJSON((folder / "envmodel_config.json").string());
    for (const auto& [name, values] : expanded.items()) {
        EXPECT_EQ(values["BMC_CNT"], 50);
        EXPECT_EQ(values["SECTIONS"], 4);
    }
    vfm::test::setMortyLiveMode(true);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["BMC_CNT"], 50);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"BMC_CNT":100,"SECTIONS":4}})", task_path);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["BMC_CNT"], 100);
    vfm::test::setMortyLiveMode(false);
    EXPECT_EQ(vfm::StaticHelper::readFile(path), source);
    fs::remove_all(folder);
}

TEST(MortyConfigTests, EmptyTaskSelectorUsesOnlyCentralConfig) {
    const auto folder = fs::temp_directory_path() / ("vfm-central-only-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    const auto path = folder / "envmodel_config.tpl.json";
    const std::string source = R"({"#TEMPLATE":{"!UCD":true,"!UCD_TASK":"","!UCD_EXP_NUM":4,"!BMC_CNT":30,"NUMLANES":2,"LTL_MODE":false}})";
    vfm::StaticHelper::writeTextToFile(source, path);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD_EXP_NUM":4,"BMC_CNT":50,"NUMLANES":8}})",
                                       folder / "master_templates/task_4.tpl.json");
    vfm::StaticHelper::writeTextToFile("{invalid", folder / "master_templates/task_0-4.tpl.json");
    vfm::mc::McWorkflow workflow;
    const auto config = workflow.getTemplateJSON(path.string());
    EXPECT_EQ(config["#TEMPLATE"], nlohmann::json::parse(R"({"UCD":true,"UCD_TASK":"","UCD_EXP_NUM":4,"BMC_CNT":30,"NUMLANES":2,"LTL_MODE":false})"));
    EXPECT_TRUE(workflow.putJSONIntoDataPack(folder.string(), path.filename().string()));
    workflow.preprocessAndRewriteJSONTemplate(folder.string(), path.filename().string(), nullptr);
    const auto expanded = workflow.getJSON((folder / "envmodel_config.json").string());
    ASSERT_FALSE(expanded.empty());
    for (const auto& [name, values] : expanded.items()) {
        EXPECT_EQ(values["UCD_EXP_NUM"], 4);
        EXPECT_EQ(values["BMC_CNT"], 30);
        EXPECT_EQ(values["NUMLANES"], 2);
    }
    EXPECT_EQ(vfm::StaticHelper::readFile(path), source);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"UCD_TASK":"","UCD_EXP_NUM":-1}})", path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "UCD_EXP_NUM");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD_TASK":"","UCD_EXP_NUM":4,"NUMLANES":2}})", path);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["NUMLANES"], 2);
    fs::remove_all(folder);
}

TEST(MortyConfigTests, ExplicitTaskInheritanceProtectsFinalFields) {
    const auto folder = fs::temp_directory_path() / ("vfm-task-inheritance-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    const auto path = folder / "envmodel_config.tpl.json";
    const auto parent = folder / "master_templates/task_0-4.tpl.json";
    const auto leaf = folder / "master_templates/task_4.tpl.json";
    const std::string source = R"({"#TEMPLATE":{"!UCD":true,"!UCD_TASK":"task_4.tpl.json","VALUE":1}})";
    vfm::StaticHelper::writeTextToFile(source, path);
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"","#TEMPLATE":{"VALUE":2,"!LOCKED":3}})", parent);
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"task_0-4.tpl.json","#TEMPLATE":{"VALUE":4,"UCD_EXP_NUM":4}})", leaf);
    vfm::mc::McWorkflow workflow;
    const auto config = workflow.getTemplateJSON(path.string());
    EXPECT_EQ(config["#TEMPLATE"], nlohmann::json::parse(R"({"UCD":true,"UCD_TASK":"task_4.tpl.json","VALUE":4,"LOCKED":3,"UCD_EXP_NUM":4})"));
    EXPECT_EQ(vfm::StaticHelper::readFile(path), source);
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"task_0-4.tpl.json","#TEMPLATE":{"LOCKED":3}})", leaf);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "final parameter.*LOCKED");
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"task_4.tpl.json","#TEMPLATE":{}})", parent);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "cycle");
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"missing.tpl.json","#TEMPLATE":{}})", parent);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "not found");
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"../outside.tpl.json","#TEMPLATE":{}})", parent);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "EXTENDS");
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":4,"#TEMPLATE":{}})", parent);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "EXTENDS");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{}})", parent);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"UCD_TASK":"../task_4.tpl.json"}})", path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "UCD_TASK");
    fs::remove_all(folder);
}

TEST(MortyConfigTests, FinalTaskFieldsRejectUnselectedDescendants) {
    const auto folder = fs::temp_directory_path() / ("vfm-final-task-fields-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    const auto path = folder / "envmodel_config.tpl.json";
    const auto leaf = folder / "master_templates/leaf.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"UCD_TASK":"task_7.tpl.json"}})", path);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{}})", folder / "master_templates/task_7.tpl.json");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"!LOCKED":30}})", folder / "master_templates/base.tpl.json");
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"base.tpl.json","#TEMPLATE":{}})", folder / "master_templates/middle.tpl.json");
    vfm::mc::McWorkflow workflow;
    for (const auto& source : {R"({"EXTENDS":"middle.tpl.json","#TEMPLATE":{"LOCKED":30}})",
                               R"({"EXTENDS":"middle.tpl.json","#TEMPLATE":{"!LOCKED":30}})"}) {
        vfm::StaticHelper::writeTextToFile(source, leaf);
        EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE),
                    "leaf.tpl.json.*final parameter.*LOCKED.*base.tpl.json");
    }
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"UCD_TASK":""}})", path);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["UCD_TASK"], "");
    fs::remove_all(folder);
}

TEST(MortyConfigTests, FinalTemplatesRejectUnselectedChildren) {
    const auto folder = fs::temp_directory_path() / ("vfm-final-template-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    const auto path = folder / "envmodel_config.tpl.json";
    const auto first = folder / "master_templates/task_0.tpl.json";
    const auto second = folder / "master_templates/task_1.tpl.json";
    const auto child = folder / "master_templates/custom.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"UCD_TASK":"task_0.tpl.json"}})", path);
    vfm::StaticHelper::writeTextToFile(R"({"!#TEMPLATE":{"UCD_EXP_NUM":0}})", first);
    vfm::StaticHelper::writeTextToFile(R"({"!#TEMPLATE":{"UCD_EXP_NUM":1}})", second);
    vfm::mc::McWorkflow workflow;
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["UCD_EXP_NUM"], 0);
    vfm::StaticHelper::writeTextToFile(R"({"EXTENDS":"task_1.tpl.json","#TEMPLATE":{}})", child);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE),
                "custom.tpl.json.*final template.*task_1.tpl.json");
    fs::remove(child);
    vfm::StaticHelper::writeTextToFile(R"({"!#TEMPLATE":{"UCD":true,"UCD_TASK":"task_0.tpl.json"}})", path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE),
                "task_0.tpl.json.*final template.*envmodel_config");
    vfm::StaticHelper::writeTextToFile(R"({"!#TEMPLATE":{"UCD":true,"UCD_TASK":"","UCD_EXP_NUM":0}})", path);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["UCD_EXP_NUM"], 0);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true},"!#TEMPLATE":{"UCD":true}})", path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "Duplicate #TEMPLATE");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"UCD_TASK":"task_0.tpl.json"}})", path);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{},"!#TEMPLATE":{}})", first);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "Duplicate #TEMPLATE");
    fs::remove_all(folder);
}

TEST(MortyConfigTests, TaskRangesPreserveIdentityAndExactPrecedence) {
    const auto folder = fs::temp_directory_path() / ("vfm-task-ranges-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    const auto path = folder / "envmodel_config.tpl.json";
    const auto range_path = folder / "master_templates/task_0-4.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"BMC_CNT":100}})", range_path);
    vfm::mc::McWorkflow workflow;
    for (const auto task : {0, 1, 2, 3, 4, 5}) {
        const auto central = nlohmann::json{{"#TEMPLATE", {{"UCD_EXP_NUM", task}, {"BMC_CNT", 30}}}};
        vfm::StaticHelper::writeTextToFile(central.dump(), path);
        const auto config = workflow.getTemplateJSON(path.string());
        EXPECT_EQ(config["#TEMPLATE"]["UCD_EXP_NUM"], task);
        EXPECT_EQ(config["#TEMPLATE"]["BMC_CNT"], task <= 4 ? 100 : 30);
    }
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD_EXP_NUM":2,"BMC_CNT":30}})", path);
    const auto overlap = folder / "master_templates/task_2-6.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"BMC_CNT":200}})", overlap);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "Overlapping");
    const auto exact = folder / "master_templates/task_2.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"NUMLANES":8}})", exact);
    const auto config = workflow.getTemplateJSON(path.string());
    EXPECT_EQ(config["#TEMPLATE"]["BMC_CNT"], 30);
    EXPECT_EQ(config["#TEMPLATE"]["NUMLANES"], 8);
    EXPECT_EQ(config["#TEMPLATE"]["UCD_EXP_NUM"], 2);
    fs::remove(exact);
    fs::remove(overlap);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD_EXP_NUM":4}})", range_path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "cannot change UCD_EXP_NUM");
    fs::remove(range_path);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"BMC_CNT":100}})", folder / "master_templates/task_4-0.tpl.json");
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "reversed");
    fs::remove_all(folder);
}

TEST(MortyConfigTests, UcdFinalParametersAreNormalizedAndProtected) {
    const auto folder = fs::temp_directory_path() / ("vfm-final-parameters-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    const auto path = folder / "envmodel_config.tpl.json";
    const std::string source = R"({"#TEMPLATE":{"!UCD":true,"!UCD_EXP_NUM":2,"!BMC_CNT":30,"LTL_MODE":false,"NUMLANES":2,"TEXT":"!literal"}})";
    const auto expected = nlohmann::json::parse(R"({"#TEMPLATE":{"UCD":true,"UCD_EXP_NUM":2,"BMC_CNT":30,"LTL_MODE":false,"NUMLANES":2,"TEXT":"!literal"}})");
    vfm::StaticHelper::writeTextToFile(source, path);
    vfm::mc::McWorkflow workflow;
    EXPECT_EQ(workflow.getTemplateJSON(path.string()), expected);
    const auto task_path = folder / "master_templates/task_0-4.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"NUMLANES":4,"!EXTRA":7}})", task_path);
    const auto config = workflow.getTemplateJSON(path.string());
    EXPECT_EQ(config["#TEMPLATE"]["BMC_CNT"], 30);
    EXPECT_EQ(config["#TEMPLATE"]["NUMLANES"], 4);
    EXPECT_EQ(config["#TEMPLATE"]["EXTRA"], 7);
    EXPECT_FALSE(config["#TEMPLATE"].contains("!BMC_CNT"));
    EXPECT_TRUE(workflow.putJSONIntoDataPack(folder.string(), path.filename().string()));
    EXPECT_EQ(workflow.getValueForJSONKeyAsString("BMC_CNT", folder.string(), path.filename().string(), vfm::JSON_TEMPLATE_DENOTER), "30");
    workflow.preprocessAndRewriteJSONTemplate(folder.string(), path.filename().string(), nullptr);
    const auto expanded = workflow.getJSON((folder / "envmodel_config.json").string());
    for (const auto& [name, values] : expanded.items()) {
        EXPECT_EQ(values["BMC_CNT"], 30);
        EXPECT_FALSE(values.contains("!BMC_CNT"));
    }
    for (const auto& override_fields : {R"({"BMC_CNT":50})", R"({"BMC_CNT":30})", R"({"!BMC_CNT":50})",
                                       R"({"UCD_EXP_NUM":2})", R"({"UCD":false})"}) {
        vfm::StaticHelper::writeTextToFile("{\"#TEMPLATE\":" + std::string(override_fields) + "}", task_path);
        EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "final parameter");
    }
    const auto exact = folder / "master_templates/task_2.tpl.json";
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"NUMLANES":8}})", exact);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE),
                "task_0-4.tpl.json' cannot override final parameter 'UCD'");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"NUMLANES":4}})", task_path);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["NUMLANES"], 8);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"BMC_CNT":50}})", exact);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "BMC_CNT");
    EXPECT_EQ(vfm::StaticHelper::readFile(path), source);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"!BMC_CNT":30,"BMC_CNT":30}})", path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "Duplicate parameter");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"!!BMC_CNT":30}})", path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "Invalid final parameter");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":false,"!BMC_CNT":30}})", path);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["!BMC_CNT"], 30);
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE":{"UCD":true,"!BMC_CNT":30}})", path);
    EXPECT_EXIT(workflow.getTemplateJSON(path.string()), ::testing::ExitedWithCode(EXIT_FAILURE), "task_2.tpl.json' cannot override");
    fs::remove(exact);
    EXPECT_EQ(workflow.getTemplateJSON(path.string())["#TEMPLATE"]["BMC_CNT"], 30);
    fs::remove_all(folder);
}

TEST(MortyConfigTests, SparseTaskTemplatesExpandAllPriorities) {
    const auto repo = fs::absolute(fs::path(__FILE__).parent_path().parent_path());
    const auto central_path = repo / "morty/envmodel_config.tpl.json";
    const auto central = nlohmann::json::parse(vfm::StaticHelper::readFile(central_path));
    const auto folder = fs::temp_directory_path() / ("vfm-task-expansion-" + std::to_string(
        std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directories(folder / "master_templates");
    fs::copy(repo / "morty/master_templates", folder / "master_templates", fs::copy_options::recursive | fs::copy_options::overwrite_existing);
    for (const auto task : {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11}) {
        auto config = central;
        const auto selector = central["#TEMPLATE"].contains("!UCD_TASK") ? "!UCD_TASK" : "UCD_TASK";
        config["#TEMPLATE"][selector] = "task_" + std::to_string(task) + ".tpl.json";
        if (task == 1 || task == 3) {
            const auto distance = central["#TEMPLATE"].contains("!DISTANCESCALING") ? "!DISTANCESCALING" : "DISTANCESCALING";
            const auto time = central["#TEMPLATE"].contains("!TIMESCALING") ? "!TIMESCALING" : "TIMESCALING";
            config["#TEMPLATE"][distance] = "#{2500}#";
            config["#TEMPLATE"][time] = "#{1300}#";
        }
        vfm::StaticHelper::writeTextToFile(config.dump(), folder / "envmodel_config.tpl.json");
        vfm::mc::McWorkflow workflow;
        const auto effective = workflow.getTemplateJSON((folder / "envmodel_config.tpl.json").string());
        EXPECT_EQ(effective["#TEMPLATE"]["UCD_EXP_NUM"], task);
        if (task <= 4) EXPECT_EQ(effective["#TEMPLATE"]["LATERAL_LC_GRANULARITY"], 10);
        EXPECT_EQ(effective["#TEMPLATE"].value("UCD_COMPACT_ENCODING", false), task == 7 || task == 11);
        const auto priorities = vfm::StaticHelper::split(effective["#TEMPLATE"]["UCD_CONFIG_PRIOS"].get<std::string>(), ";");
        workflow.preprocessAndRewriteJSONTemplate(folder.string(), "envmodel_config.tpl.json", nullptr);
        const auto expanded = workflow.getJSON((folder / "envmodel_config.json").string());
        for (const auto& priority : priorities) {
            if (priority.empty()) continue;
            ASSERT_TRUE(expanded.contains(priority)) << task << ": " << priority;
            EXPECT_EQ(expanded[priority]["UCD_EXP_NUM"], task);
            EXPECT_EQ(expanded[priority]["NONEGOS"], effective["#TEMPLATE"]["NONEGOS"]);
            {
                ASSERT_TRUE(workflow.putJSONIntoDataPack(folder.string(), "envmodel_config.tpl.json"));
                ASSERT_TRUE(workflow.putJSONIntoDataPack(folder.string(), "envmodel_config.tpl.json", priority));
                const auto spec = vfm::macro::Script::processScript("@{@{SPEC}@.printHeap}@.id",
                    vfm::macro::Script::DataPreparation::both, false, workflow.data_, workflow.parser_);
                EXPECT_NE(spec.find("INVARSPEC"), std::string::npos) << task << ": " << spec;
                EXPECT_EQ(spec.find("@{"), std::string::npos) << task << ": " << spec;
                EXPECT_EQ(spec.find("PARSING_ERROR"), std::string::npos) << task << ": " << spec;
                const int count = expanded[priority]["NONEGOS"].get<int>();
                const double distance_scale = expanded[priority]["DISTANCESCALING"].get<double>() / 1000;
                const double velocity_scale = expanded[priority]["DISTANCESCALING"].get<double>()
                    / expanded[priority]["TIMESCALING"].get<double>();
                const auto vehicle = [](int index) { return "env.veh___6" + std::to_string(index) + "9___"; };
                std::string condition;
                if (task == 0 || task == 1 || task == 2 || task == 9 || task == 10 || task == 11) {
                    for (int index = task == 2 ? 1 : 0; index < count; ++index) {
                        if (!condition.empty()) condition += " & ";
                        const auto car = vehicle(index);
                        if (task == 0) condition += car + ".v = 0";
                        if (task == 1) condition += car + ".v = " + std::to_string(int(50 * velocity_scale));
                        if (task == 2) condition += vehicle(0) + ".on_lane_max = " + car + ".on_lane_max";
                        if (task == 9) condition += car + ".abs_pos > " + std::to_string(int(475 * distance_scale));
                        if (task == 10) condition += car + ".is_on_sec_1 = 1 & " + car + ".abs_pos > " + std::to_string(int(40 * distance_scale));
                        if (task == 11) condition += car + ".is_on_sec_" + std::to_string(1 + 2 * (index % 2)) + " = 1 & " + car + ".abs_pos > 5";
                    }
                } else if (task == 3) {
                    for (int index = 0; index < 4; ++index) {
                        if (!condition.empty()) condition += " & ";
                        condition += vehicle(index) + ".abs_pos >= " + vehicle(index + 1) + ".abs_pos - " + std::to_string(int(20 * distance_scale));
                    }
                    for (int index = 0; index < 4; ++index) condition += " & " + vehicle(index) + ".abs_pos <= " + vehicle(index + 1) + ".abs_pos";
                    for (int index = 0; index < 4; ++index) condition += " & " + vehicle(index) + ".v <= " + std::to_string(int(10 * velocity_scale));
                    condition += " & " + vehicle(4) + ".v >= " + std::to_string(int(20 * velocity_scale));
                } else if (task == 4) {
                    condition = vehicle(0) + ".abs_pos - " + vehicle(count - 1) + ".abs_pos < " + std::to_string(int(50 * distance_scale));
                    for (int index = 1; index < count; ++index) condition += " & " + vehicle(index - 1) + ".abs_pos > " + vehicle(index) + ".abs_pos";
                } else if (task == 7) {
                    condition = vehicle(0) + ".abs_pos >= " + vehicle(count - 1) + ".abs_pos & " + vehicle(1) + ".abs_pos <= " + vehicle(2) + ".abs_pos";
                }
                if (!condition.empty()) {
                    const auto compact = [](std::string value) {
                        value.erase(std::remove_if(value.begin(), value.end(), [](unsigned char ch) { return std::isspace(ch); }), value.end());
                        return value;
                    };
                    EXPECT_EQ(compact(spec), compact("INVARSPEC !(" + condition + ");")) << task << ": " << spec;
                } else if (task == 5 || task == 6) {
                    EXPECT_NE(spec.find(task == 5 ? "TRUE" : "FALSE"), std::string::npos) << task << ": " << spec;
                } else if (task == 8) {
                    EXPECT_EQ(spec, "INVARSPEC !((env.veh___609___.lane_b0 & !(env.veh___609___.lane_b1)));");
                }
            }
            const auto seed_key = central["#TEMPLATE"].contains("!UCD_START_SEED") ? "!UCD_START_SEED" : "UCD_START_SEED";
            EXPECT_EQ(expanded[priority]["UCD_START_SEED"], central["#TEMPLATE"][seed_key]);
        }
    }
    fs::remove_all(folder);
}

TEST(VfmacroTests, NilYieldsEmptyString) {
    const std::string result = vfm::macro::Script::processScript("@{}@.nil");
    ASSERT_EQ(result, "");
}

TEST(VfmacroTests, CheckedExpansionReportsParserErrors) {
    char result[256];
    EXPECT_EQ(vfm::test::expandScriptChecked("@{@veh_0.v = 7; @veh_1.v = 9; veh_0.v < veh_1.v}@.eval", result, sizeof(result)), 0);
    EXPECT_EQ(std::string(result), "1.000000");
    EXPECT_EQ(vfm::test::expandScriptChecked("@{@veh_0.v = 9; @veh_1.v = 7; veh_0.v < veh_1.v}@.eval", result, sizeof(result)), 0);
    EXPECT_EQ(std::string(result), "0.000000");
    EXPECT_NE(vfm::test::expandScriptChecked("@{0 + }@.eval", result, sizeof(result)), 0);
    EXPECT_NE(vfm::test::expandScriptChecked("@{missing_variable > 0}@.eval", result, sizeof(result)), 0);
    EXPECT_NE(std::string(result).find("missing_variable"), std::string::npos);
    EXPECT_EQ(vfm::test::expandScriptChecked("@{@vel = array(2); @vel[0] = 7; @vel[1] = 9; @i = 0; @ok = 1; while(i < 2) { @ok = ok && vel[i] > 0; @i = i + 1 }; ok}@.eval", result, sizeof(result)), 0);
    EXPECT_EQ(std::string(result), "1.000000");
    EXPECT_EQ(vfm::test::expandScriptChecked("@{@f(foo) { 1 }; foo()}@.eval", result, sizeof(result)), 0);
    EXPECT_NE(vfm::test::expandScriptChecked("@{foo()}@.eval", result, sizeof(result)), 0);
    EXPECT_NE(vfm::test::expandScriptChecked("@{@a = array(1); a[0 - 100000]}@.eval", result, sizeof(result)), 0);
    EXPECT_EQ(vfm::test::expandScriptChecked("@{1}@.eval", result, sizeof(result)), 0);
    EXPECT_EQ(std::string(result), "1.000000");
}

TEST(VfmacroTests, ScriptVariableAnnotationsDoNotAddApostrophes) {
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{42}@*.setScriptVar[test_number]\n@{test_number}@.scriptVar"),
        "test_number = 42\n42");
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{some text}@*.setScriptVar[test_text]\n@{test_text}@.scriptVar"),
        "test_text = some text\nsome text");
}

TEST(GeometryScalingTests, LegacyMetadataDefaultsGeometryToOne) {
    const vfm::ScaleDescription description(R"(
-- TIMESCALING((((2))))GNILACSEMIT
-- DISTANCESCALING((((8))))GNILACSECNATSID
-- SCALING DESCRIPTIONS
-- section_0.source.x,none
-- section_0_end,distance
-- EO SCALING DESCRIPTIONS
)");

    EXPECT_FLOAT_EQ(description.getTimeScalingFactor(), 2);
    EXPECT_FLOAT_EQ(description.getDistanceScalingFactor(), 8);
    EXPECT_FLOAT_EQ(description.getGeometryScalingFactor(), 1);
    ASSERT_EQ(description.getVariables().size(), 2);
    EXPECT_EQ(description.getVariables().front().type_, vfm::ScaleTypeEnum::none);
}

TEST(GeometryScalingTests, MetadataRoundTripKeepsScalesIndependent) {
    vfm::ScaleDescription description;
    description.setTimeScalingFactor(2);
    description.setDistanceScalingFactor(8);
    description.setGeometryScalingFactor(4);
    description.add(vfm::VariableScaleDescription("section_0.source.x,geometry"));

    const vfm::ScaleDescription restored(description.serialize());
    EXPECT_FLOAT_EQ(restored.getTimeScalingFactor(), 2);
    EXPECT_FLOAT_EQ(restored.getDistanceScalingFactor(), 8);
    EXPECT_FLOAT_EQ(restored.getGeometryScalingFactor(), 4);
    ASSERT_EQ(restored.getVariables().size(), 1);
    EXPECT_EQ(restored.getVariables().front().type_, vfm::ScaleTypeEnum::geometry);
}

TEST(GeometryScalingTests, TraceValuesUseIndependentScales) {
    vfm::ScaleDescription description;
    description.setTimeScalingFactor(2);
    description.setDistanceScalingFactor(8);
    description.setGeometryScalingFactor(4);
    description.add(vfm::VariableScaleDescription("section_0.source.x,geometry"));
    description.add(vfm::VariableScaleDescription("section_0_end,distance"));
    description.add(vfm::VariableScaleDescription("ego.v,velocity"));

    vfm::MCTrace trace;
    trace.getTrace().push_back({"1.1", {
        {"env.section_0.source.x", "-12"},
        {"section_0_end", "32"},
        {"env.ego.v", "24"},
        {"env.section_0.angle", "90"}}});
    vfm::StaticHelper::applyTimescaling(trace, description);

    const auto& values = trace.getConstTrace().front().second;
    EXPECT_FLOAT_EQ(std::stof(values.at("env.section_0.source.x")), -3);
    EXPECT_FLOAT_EQ(std::stof(values.at("section_0_end")), 4);
    EXPECT_FLOAT_EQ(std::stof(values.at("env.ego.v")), 6);
    EXPECT_EQ(values.at("env.section_0.angle"), "90");
}

TEST(TurningRadiusTests, HandlesDisabledStraightAndImpossibleTurns) {
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{90}@.minDistConnectionForTurningRadius[0,1,10,1,4,1]"), "1");
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{0}@.minDistConnectionForTurningRadius[5,1,10,1,4,1,90]"), "1");
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{180}@.minDistConnectionForTurningRadius[5,1,10,1,4,1]"), "11");
}

TEST(ConnectorGeometryTests, SharesEndpointTangentsAndLaneOffsets) {
    const auto curve = vfm::bezier::connectorBezier({0, 0}, {1, 0}, {4, 4}, {0, 1}, 1);
    EXPECT_FLOAT_EQ(curve[0].x, 0);
    EXPECT_FLOAT_EQ(curve[0].y, -1);
    EXPECT_FLOAT_EQ(curve[3].x, 5);
    EXPECT_FLOAT_EQ(curve[3].y, 4);
    EXPECT_FLOAT_EQ(curve[1].y, curve[0].y);
    EXPECT_FLOAT_EQ(curve[2].x, curve[3].x);
    EXPECT_GT(curve[1].x, curve[0].x);
    EXPECT_LT(curve[2].y, curve[3].y);
}

TEST(ConnectorGeometryTests, CurvatureBoundAcceptsWideTurnsAndRejectsCusps) {
    const auto wide_turn = vfm::bezier::connectorBezier({0, 0}, {1, 0}, {8, 8}, {0, 1});
    EXPECT_TRUE(vfm::bezier::hasMinimumRadius(wide_turn, 5));
    EXPECT_FALSE(vfm::bezier::hasMinimumRadius(wide_turn, 6));
    EXPECT_TRUE(vfm::bezier::hasMinimumRadius(
        vfm::bezier::connectorBezier({0, 0}, {1, 0}, {10, 0}, {1, 0}), 1000));
    EXPECT_FALSE(vfm::bezier::hasMinimumRadius({{{0, 0}, {1, 0}, {-1, 0}, {0, 0}}}, 1));
    EXPECT_FALSE(vfm::bezier::hasMinimumRadius({{{0, 0}, {0, 0}, {0, 0}, {0, 0}}}, 1));
}

TEST(ConnectorGeometryTests, CurvatureBoundCoversEndpointRounding) {
    const auto nominal = vfm::bezier::connectorBezier({0, 0}, {1, 0}, {8, 8}, {0, 1});
    ASSERT_TRUE(vfm::bezier::hasMinimumRadius(nominal, 2, 0.75));
    for (int direction = 0; direction < 360; direction += 15) {
        const float radians = direction * std::acos(-1.0f) / 180;
        const auto displaced = vfm::bezier::connectorBezier({0, 0}, {1, 0},
            {8 + 0.75f * std::cos(radians), 8 + 0.75f * std::sin(radians)}, {0, 1});
        EXPECT_LE(vfm::bezier::maxCurvature(displaced[0], displaced[1], displaced[2], displaced[3]), 0.5f);
    }
}

TEST(ConnectorGeometryTests, PreservesLegacyArclengthRounding) {
    const float pi = 3.1415926536f;
    for (int lanes = 1; lanes <= 3; ++lanes) {
        for (int lane = 0; lane < lanes; ++lane) {
            const float offset = (lane - (lanes - 1.0f) / 2) * 4;
            for (int degrees = 0; degrees < 360; degrees += 15) {
                const float angle = degrees * pi / 180;
                const vfm::Vec2D backward{std::cos(angle - pi), std::sin(angle - pi)};
                const vfm::Vec2D normal{std::cos(angle + pi / 2), std::sin(angle + pi / 2)};
                const vfm::Vec2D heading{std::cos(angle), std::sin(angle)};
                for (const float distance : {1.0f, 3.0f, 5.0f, 10.0f, 20.0f, 50.0f}) {
                    const vfm::Vec2D start{0, offset};
                    const vfm::Vec2D end = vfm::Vec2D{distance, 0} - backward * distance + normal * offset;
                    const float handle = start.distance(end) / 3;
                    const float legacy = vfm::bezier::arcLength(1, start, {handle, offset}, end + backward * handle, end);
                    const auto curve = vfm::bezier::connectorBezier({0, 0}, {1, 0},
                        vfm::Vec2D{distance, 0} + heading * distance, heading, -offset);
                    EXPECT_EQ(std::round(vfm::bezier::arcLength(1, curve[0], curve[1], curve[2], curve[3])),
                        std::round(legacy)) << "lanes=" << lanes << " lane=" << lane
                        << " angle=" << degrees << " distance=" << distance;
                }
            }
        }
    }
}

TEST(TurningRadiusTests, ConvertsGeometryUnitsAndMirrorsTurns) {
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{90}@.minDistConnectionForTurningRadius[5,1,10,1,4,1,90]"), "8");
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{270}@.minDistConnectionForTurningRadius[5,1,10,1,4,1,90]"), "8");
    EXPECT_EQ(vfm::macro::Script::processScript(
        "@{90}@.minDistConnectionForTurningRadius[5,4,40,1,4,4,90]"), "32");
}

TEST(TurningRadiusTests, QuantizedConnectorsRespectMinimumRadius) {
    const int distance = std::stoi(vfm::macro::Script::processScript(
        "@{80}@.minDistConnectionForTurningRadius[2,6,16,1,4,2]"));
    ASSERT_LE(distance, 16);

    const float heading = 80 * std::acos(-1.0f) / 180;
    const int cosine = static_cast<int>(std::round(100 * std::cos(heading)));
    const int sine = static_cast<int>(std::round(100 * std::sin(heading)));
    const vfm::Vec2D origin{0, 0};
    const vfm::Vec2D target{
        static_cast<float>(distance * (100 + cosine) / 100) / 2,
        static_cast<float>(distance * sine / 100) / 2};
    const auto handles = vfm::bezier::getNiceBetweenPoints(
        origin, vfm::Vec2D{-1, 0}, target,
        target + vfm::Vec2D{std::cos(heading), std::sin(heading)});

    const float curvature = vfm::bezier::maxCurvature(
        origin, handles[0], handles[2], target);
    EXPECT_LE(curvature, 0.5f) << "Actual turning radius: " << 1 / curvature;
}

TEST(TurningRadiusTests, BoundsCoverRotationsNegativeCoordinatesAndLargerDistances) {
    const float length = 2.5f;
    const float pi = std::acos(-1.0f);
    const auto model_direction = [](const int degrees) {
        const float radians = degrees / 360.0f * 2 * 3.1415f;
        return vfm::Vec2D{std::round(100 * std::cos(radians)), std::round(100 * std::sin(radians))};
    };
    for (const int units : {1, 2, 4}) {
        const float error = std::sqrt(2.0f) * (1.0f / units + 0.0052f * length) + 0.0001f;
        for (const int lanes : {1, 2}) {
            for (const int turn : {0, 45, 90, 270}) {
                const int maximum = 20 * units;
                const int minimum = std::stoi(vfm::macro::Script::processScript(
                    "@{" + std::to_string(turn) + "}@.minDistConnectionForTurningRadius[2,"
                    + std::to_string(3 * units) + "," + std::to_string(maximum) + ","
                    + std::to_string(lanes) + ",4," + std::to_string(units) + ",15," + std::to_string(error) + "]"));
                ASSERT_LE(minimum, maximum) << "units=" << units << " lanes=" << lanes << " turn=" << turn;
                for (int distance = minimum; distance <= maximum; ++distance) {
                    for (int heading = 0; heading < 360; heading += 15) {
                        const int target_heading = (heading + turn) % 360;
                        const vfm::Vec2D direction{std::cos(heading * pi / 180), std::sin(heading * pi / 180)};
                        const vfm::Vec2D next_direction{std::cos(target_heading * pi / 180), std::sin(target_heading * pi / 180)};
                        const auto model_sum = model_direction(heading) + model_direction(target_heading);
                        const auto model_source = model_direction(heading) * (length * units / 100);
                        const vfm::Vec2D drain{std::trunc(model_source.x) / units, std::trunc(model_source.y) / units};
                        const vfm::Vec2D target = drain + vfm::Vec2D{
                            std::trunc(distance * model_sum.x / 100) / units,
                            std::trunc(distance * model_sum.y / 100) / units};
                        for (int lane = 0; lane < lanes; ++lane) {
                            const auto curve = vfm::bezier::connectorBezier(direction * length, direction,
                                target, next_direction, (lane - (lanes - 1.0f) / 2) * 4);
                            EXPECT_LE(vfm::bezier::maxCurvature(curve[0], curve[1], curve[2], curve[3]), 0.50001f)
                                << "units=" << units << " turn=" << turn << " heading=" << heading
                                << " distance=" << distance << " lane=" << lane;
                        }
                    }
                }
            }
        }
    }
}

static void expectSmvCommentsWithoutApostrophes(const std::string& source) {
    std::istringstream lines(source);
    std::string line;
    size_t line_number = 0;
    while (std::getline(lines, line)) {
        ++line_number;
        const auto comment_start = line.find("--");
        if (comment_start != std::string::npos) {
            EXPECT_EQ(line.find('\'', comment_start), std::string::npos)
                << "Apostrophe in SMV comment at line " << line_number << ": " << line;
        }
    }
}

TEST(SmvTemplateTests, CommentsContainNoApostrophes) {
    const auto template_path = fs::absolute(fs::path(__FILE__).parent_path().parent_path() / "src/templates");
    size_t template_count = 0;
    for (const auto& entry : fs::directory_iterator(template_path)) {
        if (entry.is_regular_file() && entry.path().extension() == ".tpl") {
            ++template_count;
            SCOPED_TRACE(entry.path().string());
            expectSmvCommentsWithoutApostrophes(vfm::StaticHelper::readFile(entry.path()));
        }
    }
    EXPECT_GT(template_count, 0);
}

static std::string expandCompactUcdTemplate(const std::string& settings = "") {
    const auto template_path = fs::absolute(fs::path(__FILE__).parent_path().parent_path() / "src/templates");
    return vfm::macro::Script::processScript(
        "@{" + template_path.string() + "}@***********.stringToHeap[MY_PATH].nil\n" + R"(
@{@UCD=true; @EGOLESS=true; @UCD_COMPACT_ENCODING=true; @SIMPLE_LC=true;
  @SECTIONS=1; @SEGMENTS=1; @NONEGOS=5; @NUMLANES=2; @LATERAL_LC_GRANULARITY=10;
  @MODEL_INTERSECTION_GEOMETRY=false; @TIMESCALING=2000; @DISTANCESCALING=4000;
  @MINACCELNONEGO=-3; @MAXACCELNONEGO=3; @MAX_JUMP_OVER_TECHNICAL_LANES=7;
  @MAX_JUMP_UNTIL_VELOCITY=3; @MIN_JUMP_FROM_VELOCITY=12;
  @MIN_TIME_BETWEEN_LANECHANGES=0; @UCD_MIN_VELOCITY_TO_ALLOW_LC=1;}@***********.eval.nil
)" + settings + "\n@{EnvModel.tpl}@********.include\n");
}

TEST(SmvTemplateTests, CompactUcdKeepsTheLegacyModeAvailable) {
    const auto compact = expandCompactUcdTemplate();
    const auto legacy = expandCompactUcdTemplate("@{@UCD_COMPACT_ENCODING=false;}@***********.eval.nil");
    EXPECT_EQ(compact.find("@{"), std::string::npos);
    EXPECT_EQ(compact.find("#error"), std::string::npos);
    EXPECT_NE(compact.find("lane_coordinate : integer;"), std::string::npos);
    EXPECT_EQ(compact.find("INVAR ego.a = veh___609___.a;"), std::string::npos);
    EXPECT_EQ(legacy.find("lane_coordinate : integer;"), std::string::npos);
    EXPECT_EQ(legacy.find("VFM_TASK7_PARKED"), std::string::npos);
    EXPECT_NE(legacy.find("veh___609___.a : integer;"), std::string::npos);
    EXPECT_NE(legacy.find("INVAR ego.a = veh___609___.a;"), std::string::npos);
}

TEST(SmvTemplateTests, CompactUcdAcceptsDifferentCountsScalingAndLimits) {
    const auto model = expandCompactUcdTemplate(R"(
@{@NONEGOS=10; @NUMLANES=3; @LATERAL_LC_GRANULARITY=1;
  @TIMESCALING=1000; @DISTANCESCALING=2000; @MINACCELNONEGO=-5; @MAXACCELNONEGO=2;
  @MAX_JUMP_OVER_TECHNICAL_LANES=3; @MAXSPEEDNONEGO=20;
  @MIN_TIME_BETWEEN_LANECHANGES=2;}@***********.eval.nil
@{@(40)@}@***********.stringToHeap[FIXED_SECTION_LENGTHs].nil
)");
    EXPECT_EQ(model.find("@{"), std::string::npos);
    EXPECT_EQ(model.find("#error"), std::string::npos);
    EXPECT_NE(model.find("veh___699___.lane_coordinate : integer;"), std::string::npos);
    EXPECT_NE(model.find("veh___699___.lane_coordinate <= 6;"), std::string::npos);
    EXPECT_NE(model.find("VFM_TASK7_PARKED_POS_9 <= 80"), std::string::npos);
    EXPECT_NE(model.find("veh___699___.lane_b3 := veh___699___.lane_coordinate >= 5 & veh___699___.lane_coordinate <= 7;"), std::string::npos);
}

TEST(SmvTemplateTests, CompactOptionOffPreservesNonUcdEgoAndAcceleration) {
        const auto model = expandCompactUcdTemplate(R"(
@{@UCD=false; @UCD_COMPACT_ENCODING=false; @EGOLESS=false; @SIMPLE_LC=false;
    @NUMLANES=3; @LATERAL_LC_GRANULARITY=0; @NONEGOS=2;}@***********.eval.nil
)");
        EXPECT_EQ(model.find("@{"), std::string::npos);
        EXPECT_EQ(model.find("#error UCD_COMPACT_ENCODING"), std::string::npos);
        EXPECT_EQ(model.find("VFM_TASK7_PARKED"), std::string::npos);
        EXPECT_EQ(model.find("lane_coordinate : integer;"), std::string::npos);
        EXPECT_NE(model.find("veh___609___.a : integer;"), std::string::npos);
        EXPECT_NE(model.find("veh___619___.a : integer;"), std::string::npos);
        EXPECT_NE(model.find("ego.a := veh___609___.a;"), std::string::npos);
        EXPECT_NE(model.find("next(ego.v) := min(max(ego.v + ego.a, -ego.max_vel), ego.max_vel);"), std::string::npos);
        EXPECT_NE(model.find("veh___619___.do_lane_change : boolean;"), std::string::npos);
}

TEST(SmvTemplateTests, CompactUcdOnlyRejectsUnsupportedDynamics) {
    const auto unsupported = expandCompactUcdTemplate("@{@EGOLESS=false;}@***********.eval.nil");
    const auto zero_divisor = expandCompactUcdTemplate("@{@MIN_JUMP_FROM_VELOCITY=3;}@***********.eval.nil");
    EXPECT_NE(unsupported.find("#error UCD_COMPACT_ENCODING"), std::string::npos);
    EXPECT_NE(zero_divisor.find("#error UCD_COMPACT_ENCODING"), std::string::npos);
}

TEST(SmvTemplateTests, CompactUcdFallsBackWithoutStationaryLaneHold) {
    const auto model = expandCompactUcdTemplate("@{@UCD_MIN_VELOCITY_TO_ALLOW_LC=0;}@***********.eval.nil");
    EXPECT_EQ(model.find("#error"), std::string::npos);
    EXPECT_EQ(model.find("#if defined(VFM_TASK7_PARKED_POS_"), std::string::npos);
    EXPECT_NE(model.find("#define VFM_TASK7_PARKED_2 0"), std::string::npos);
}

TEST(SmvTemplateTests, Task11ConnectorOverspeedCanOnlyRecover) {
    const auto model = expandCompactUcdTemplate("@{@SECTIONS=2; @UCD_EXP_NUM=11;}@***********.eval.nil");
    const auto other = expandCompactUcdTemplate("@{@SECTIONS=2; @UCD_EXP_NUM=10;}@***********.eval.nil");
    EXPECT_EQ(model.find("@{"), std::string::npos);
    EXPECT_NE(model.find("next(veh___609___.v) < veh___609___.v"), std::string::npos);
    EXPECT_NE(model.find("veh___609___.is_traversing_from_sec_0_to_sec_1 = 1\n                 & veh___609___.v > 40"), std::string::npos);
    EXPECT_EQ(other.find("next(veh___609___.v) < veh___609___.v"), std::string::npos);
    EXPECT_NE(other.find("(veh___609___.v <= 40 & veh___609___.lane_single)"), std::string::npos);
    EXPECT_NE(model.find("next(veh___609___.is_traversing_from_sec_0_to_sec_1) = 1 -> next(veh___609___.lane_single);"), std::string::npos);
    EXPECT_EQ(model.find("next(veh___609___.is_traversing_from_sec_0_to_sec_1) = 1 -> veh___609___.lane_single;"), std::string::npos);
}

TEST(SmvTemplateTests, SlowVehicleBetweenLanesMayFinishLaneChangeWhileSpeedingUp) {
    for (const bool compact : {false, true}) {
        SCOPED_TRACE(compact ? "compact" : "legacy");
        const auto model = expandCompactUcdTemplate(compact ? "" : "@{@UCD_COMPACT_ENCODING=false;}@***********.eval.nil");
        ASSERT_EQ(model.find("@{"), std::string::npos);
        EXPECT_NE(model.find("TRANS veh___609___.time_since_last_lc < min_time_between_lcs | abs(veh___609___.v) < 2 "
            "& (veh___609___.lane_single | abs(next(veh___609___.v)) < 2) -> veh___609___.lane_unchanged;"), std::string::npos);
        EXPECT_EQ(model.find("abs(veh___609___.v) < 2 -> veh___609___.lane_unchanged;"), std::string::npos);
    }
}

TEST(SmvTemplateTests, SecletBoundaryOrderingRequiresLateralOverlap) {
    for (const bool compact : {false, true}) {
        SCOPED_TRACE(compact ? "compact" : "legacy");
        const auto model = expandCompactUcdTemplate(compact ? "" : "@{@UCD_COMPACT_ENCODING=false;}@***********.eval.nil");
        ASSERT_EQ(model.find("@{"), std::string::npos);
        ASSERT_EQ(model.find("#error"), std::string::npos);
        EXPECT_NE(model.find("DEFINE veh_1_and_veh_0_laterally_overlapping := veh___619___.laterally_overlapping_with_veh_0;"), std::string::npos);
        EXPECT_NE(model.find("DEFINE veh_0_and_veh_1_laterally_overlapping := veh_1_and_veh_0_laterally_overlapping;"), std::string::npos);
        for (const std::string relation : {"<", ">"}) {
            EXPECT_NE(model.find("(veh_1_and_veh_0_on_same_seclet & veh_1_and_veh_0_laterally_overlapping -> veh___609___.abs_pos "
                + relation + " veh___619___.abs_pos)"), std::string::npos);
            EXPECT_EQ(model.find("(veh_1_and_veh_0_on_same_seclet -> veh___609___.abs_pos "
                + relation + " veh___619___.abs_pos)"), std::string::npos);
        }
    }
}

TEST(SmvTemplateTests, OvertakingChecksRequireUnchangedSecletCoordinates) {
    for (const bool compact : {false, true}) {
        SCOPED_TRACE(compact ? "compact" : "legacy");
        const auto model = expandCompactUcdTemplate(compact ? "" : "@{@UCD_COMPACT_ENCODING=false;}@***********.eval.nil");
        ASSERT_EQ(model.find("@{"), std::string::npos);
        ASSERT_EQ(model.find("#error"), std::string::npos);
        std::string normalized;
        for (const unsigned char character : model) {
            if (!std::isspace(character)) normalized += character;
        }
        EXPECT_NE(normalized.find("veh_1_and_veh_0_on_same_seclet"
            "&!veh___619___.has_arrived_at_next_seclet_in_last_cycle"
            "&!veh___619___.has_arrived_at_previous_seclet_in_last_cycle"
            "&!veh___609___.has_arrived_at_next_seclet_in_last_cycle"
            "&!veh___609___.has_arrived_at_previous_seclet_in_last_cycle->("), std::string::npos);
        EXPECT_NE(model.find("veh___609___.prev_abs_pos < veh___619___.prev_abs_pos"), std::string::npos);
        EXPECT_NE(model.find("veh___619___.prev_abs_pos < veh___609___.prev_abs_pos"), std::string::npos);
    }
}

static std::string expandCrossingTemplate(const std::string& settings = "") {
    return expandCompactUcdTemplate(R"(
@{@SECTIONS=4; @NONEGOS=2; @MODEL_INTERSECTION_GEOMETRY=true; @UCD_COMPACT_ENCODING=false; @UCD_EXP_NUM=11;
  @VEHICLE_LENGTH=5; @VEHICLE_WIDTH=200; @CROSSING_SAFETY_MARGIN=20;}@***********.eval.nil
@{@(0)@@(1)@@(2)@@(3)@}@***********.stringToHeap[FIXED_SECTION_IDs].nil
@{@(0)@@(110)@@(100)@@(100)@}@***********.stringToHeap[FIXED_SECTION_SOURCE_Xs].nil
@{@(0)@@(0)@@(-100)@@(10)@}@***********.stringToHeap[FIXED_SECTION_SOURCE_Ys].nil
@{@(0)@@(0)@@(90)@@(90)@}@***********.stringToHeap[FIXED_SECTION_ANGLEs].nil
@{@(100)@@(100)@@(100)@@(100)@}@***********.stringToHeap[FIXED_SECTION_LENGTHs].nil
@{@(@(0)@@(@(1)@)@)@@(@(1)@@(@(-1)@)@)@@(@(2)@@(@(3)@)@)@@(@(3)@@(@(-1)@)@)@}@***********.stringToHeap[FIXED_SECTION_CONNECTORS].nil
)" + settings);
}

TEST(SmvTemplateTests, PerpendicularCrossingUsesVehicleBoxExtents) {
    const auto model = expandCrossingTemplate();
    ASSERT_EQ(model.find("@{"), std::string::npos);
    ASSERT_NE(model.find("station_on_straight_route_0_to_1"), std::string::npos);
    EXPECT_NE(model.find("abs(veh___609___.station_on_straight_route_0_to_1 - -14) < 14"), std::string::npos);
    EXPECT_EQ(model.find("Swept OBB check"), std::string::npos);
}

TEST(SmvTemplateTests, StraightRouteChecksCarsOnDifferentSeclets) {
    const auto model = expandCrossingTemplate();
    ASSERT_EQ(model.find("@{"), std::string::npos);
    for (const std::string route : { "0_to_1", "2_to_3" }) {
        EXPECT_NE(model.find("INVAR cnt = 0 | !(veh___619___.on_straight_route_" + route + " & veh___609___.on_straight_route_" + route
            + " & !veh_1_and_veh_0_on_same_seclet\n   & veh___619___.laterally_overlapping_with_veh_0\n"
            "   & abs(veh___619___.station_on_straight_route_" + route + " - veh___609___.station_on_straight_route_" + route
            + ") <= veh_length);"), std::string::npos) << route;
    }
}

TEST(SmvTemplateTests, FactoredCrossingPreservesPairsAndLegacySwitch) {
    const std::string settings = "@{@NONEGOS=8; @NUMLANES=3; @LATERAL_LC_GRANULARITY=0;}@***********.eval.nil";
    const auto legacy = expandCrossingTemplate(settings);
    const auto factored = expandCrossingTemplate(settings + "@{@FACTORED_CROSSING_CHECKS=true;}@***********.eval.nil");
    ASSERT_EQ(factored.find("@{"), std::string::npos);
    ASSERT_EQ(factored.find("#error"), std::string::npos);
    EXPECT_EQ(legacy.find("_lane_0_first :="), std::string::npos);
    EXPECT_NE(legacy.find("veh_0_on_0_to_1_and_veh_0_on_2_to_3_lanes_"), std::string::npos);
    EXPECT_EQ(factored.find("_lanes_0_overlapping"), std::string::npos);
    EXPECT_NE(factored.find("veh_0_on_0_to_1_and_veh_0_on_2_to_3_overlapping := FALSE"), std::string::npos);
    EXPECT_NE(factored.find("INVAR cnt = 0 | !veh_7_on_0_to_1_and_veh_7_on_2_to_3_overlapping;"), std::string::npos);
    EXPECT_NE(factored.find("veh_0_crossing_0_1_2_3_lane_0_first"), std::string::npos);
    EXPECT_LT(factored.size(), legacy.size());
}

TEST(SmvTemplateTests, FactoredCrossingDefinesExcludedLaneCasesAsFalse) {
    const auto model = expandCrossingTemplate(
        "@{@NONEGOS=2; @NUMLANES=3; @LATERAL_LC_GRANULARITY=0;"
        " @FACTORED_CROSSING_CHECKS=true;}@***********.eval.nil");
    ASSERT_EQ(model.find("@{"), std::string::npos);
    ASSERT_EQ(model.find("#error"), std::string::npos);
    EXPECT_NE(model.find("DEFINE veh_0_crossing_0_1_2_3_lane_0_first := FALSE;"), std::string::npos);
    EXPECT_NE(model.find("DEFINE veh_1_crossing_0_1_2_3_lane_0_second := FALSE;"), std::string::npos);
    EXPECT_NE(model.find("veh_0_crossing_0_1_2_3_lane_1_first :=\n"), std::string::npos);
    EXPECT_NE(model.find("| (veh_0_crossing_0_1_2_3_lane_0_first & veh_1_crossing_0_1_2_3_lane_0_second)"), std::string::npos);
}

static std::string withoutWhitespace(const std::string& text) {
    std::string result;
    for (const unsigned char character : text) {
        if (!std::isspace(character)) result += static_cast<char>(character);
    }
    return result;
}

static const std::string compact_location_settings =
    "@{@NONEGOS=4; @MAXOUTGOINGCONNECTIONS=1; @ALLOW_ZEROLENGTH_SECTIONS=false;}@***********.eval.nil";

// Cars 0 and 2 stay on the road 0 -> 1, cars 1 and 3 on the road 2 -> 3; cars without an entry may use every section.
static const std::string alternating_allowed_sections =
    "@{@(@(0)@@(@(0)@@(1)@)@)@@(@(1)@@(@(2)@@(3)@)@)@@(@(2)@@(@(0)@@(1)@)@)@@(@(3)@@(@(2)@@(3)@)@)@}@***********.stringToHeap[NONEGO_ALLOWED_SECTIONS].nil";

TEST(SmvTemplateTests, CompactLocationStateIsOptIn) {
    const auto model = expandCrossingTemplate(compact_location_settings + alternating_allowed_sections);
    ASSERT_EQ(model.find("@{"), std::string::npos);
    ASSERT_EQ(model.find("#error"), std::string::npos);
    EXPECT_NE(model.find("VAR veh___609___.is_traversing_from_sec_1_to_sec_0 : 0..1;"), std::string::npos);
    EXPECT_NE(model.find("VAR veh___609___.is_on_sec_2 : 0..1;"), std::string::npos);
    EXPECT_EQ(model.find("on_same_seclet := FALSE"), std::string::npos);
    EXPECT_NE(withoutWhitespace(model).find("DEFINEveh_1_and_veh_0_on_same_seclet:="
        "veh___619___.on_straight_section=veh___609___.on_straight_section"), std::string::npos);
}

TEST(SmvTemplateTests, CompactLocationStateDropsConnectionsAbsentFromTheRoadGraph) {
    const auto model = expandCrossingTemplate(compact_location_settings + "@{@COMPACT_LOCATION_STATE=true;}@***********.eval.nil");
    ASSERT_EQ(model.find("@{"), std::string::npos);
    ASSERT_EQ(model.find("#error"), std::string::npos);
    EXPECT_NE(model.find("DEFINE veh___609___.is_traversing_from_sec_1_to_sec_0 := 0;"), std::string::npos);
    EXPECT_EQ(model.find("VAR veh___609___.is_traversing_from_sec_1_to_sec_0"), std::string::npos);
    EXPECT_EQ(model.find("next(veh___609___.is_traversing_from_sec_1_to_sec_0)"), std::string::npos);
    EXPECT_NE(model.find("VAR veh___609___.is_traversing_from_sec_0_to_sec_1 : 0..1;"), std::string::npos);
    EXPECT_NE(model.find("next(veh___609___.is_traversing_from_sec_0_to_sec_1) := case"), std::string::npos);
    EXPECT_NE(model.find("VAR veh___609___.is_on_sec_2 : 0..1;"), std::string::npos);
    EXPECT_EQ(model.find("on_same_seclet := FALSE"), std::string::npos);
    EXPECT_LT(model.size(), expandCrossingTemplate(compact_location_settings).size());
}

TEST(SmvTemplateTests, NonegoAllowedSectionsKeepVehiclesOnTheirRoads) {
    const std::string settings = "@{@NONEGOS=5; @MAXOUTGOINGCONNECTIONS=1; @ALLOW_ZEROLENGTH_SECTIONS=false;"
        " @COMPACT_LOCATION_STATE=true;}@***********.eval.nil\n" + alternating_allowed_sections;
    const auto model = expandCrossingTemplate(settings);
    ASSERT_EQ(model.find("@{"), std::string::npos);
    ASSERT_EQ(model.find("#error"), std::string::npos);
    EXPECT_NE(model.find("VAR veh___609___.is_on_sec_0 : 0..1;"), std::string::npos);
    EXPECT_NE(model.find("DEFINE veh___609___.is_on_sec_2 := 0;"), std::string::npos);
    EXPECT_EQ(model.find("next(veh___609___.is_on_sec_2)"), std::string::npos);
    EXPECT_NE(model.find("DEFINE veh___619___.is_on_sec_0 := 0;"), std::string::npos);
    EXPECT_NE(model.find("VAR veh___619___.is_traversing_from_sec_2_to_sec_3 : 0..1;"), std::string::npos);
    EXPECT_NE(model.find("DEFINE veh___609___.is_traversing_from_sec_2_to_sec_3 := 0;"), std::string::npos);
    // Cars on different roads never share a seclet; all other pairs keep the comparison of their location variables.
    EXPECT_NE(model.find("DEFINE veh_1_and_veh_0_on_same_seclet := FALSE;"), std::string::npos);
    const auto normalized = withoutWhitespace(model);
    EXPECT_NE(normalized.find("DEFINEveh_2_and_veh_0_on_same_seclet:="
        "veh___629___.on_straight_section=veh___609___.on_straight_section"), std::string::npos);
    // A car without an entry stays unrestricted.
    EXPECT_NE(model.find("VAR veh___649___.is_on_sec_3 : 0..1;"), std::string::npos);
    EXPECT_EQ(model.find("DEFINE veh_4_and_veh_0_on_same_seclet := FALSE"), std::string::npos);
    EXPECT_NE(normalized.find("DEFINEveh_4_and_veh_1_on_same_seclet:="
        "veh___649___.on_straight_section=veh___619___.on_straight_section"), std::string::npos);
}

TEST(SmvTemplateTests, NonegoAllowedSectionsAreIgnoredWithoutCompactLocationState) {
    const auto model = expandCrossingTemplate("@{@NONEGOS=5; @MAXOUTGOINGCONNECTIONS=1;}@***********.eval.nil\n"
        + alternating_allowed_sections);
    ASSERT_EQ(model.find("@{"), std::string::npos);
    EXPECT_NE(model.find("VAR veh___609___.is_on_sec_2 : 0..1;"), std::string::npos);
    EXPECT_EQ(model.find("on_same_seclet := FALSE"), std::string::npos);
}

TEST(SmvTemplateTests, CompactLocationStateRequiresNoZeroLengthSections) {
    const auto rejected = expandCrossingTemplate("@{@NONEGOS=2; @COMPACT_LOCATION_STATE=true;"
        " @ALLOW_ZEROLENGTH_SECTIONS=true;}@***********.eval.nil");
    EXPECT_NE(rejected.find("#error COMPACT_LOCATION_STATE requires ALLOW_ZEROLENGTH_SECTIONS = false"), std::string::npos);
    const auto accepted = expandCrossingTemplate("@{@NONEGOS=2; @COMPACT_LOCATION_STATE=true;"
        " @ALLOW_ZEROLENGTH_SECTIONS=false;}@***********.eval.nil");
    EXPECT_EQ(accepted.find("#error"), std::string::npos);
}

TEST(SmvTemplateTests, FiniteLaneCoordinateUsesTheTechnicalLaneRange) {
    const auto unbounded = expandCompactUcdTemplate();
    const auto finite = expandCompactUcdTemplate("@{@FINITE_LANE_COORDINATE=true;}@***********.eval.nil");
    const auto legacy = expandCompactUcdTemplate("@{@UCD_COMPACT_ENCODING=false; @FINITE_LANE_COORDINATE=true;}@***********.eval.nil");
    ASSERT_EQ(finite.find("@{"), std::string::npos);
    ASSERT_EQ(finite.find("#error"), std::string::npos);
    EXPECT_NE(unbounded.find("veh___609___.lane_coordinate : integer;"), std::string::npos);
    EXPECT_EQ(unbounded.find("lane_coordinate : 0 .. 22;"), std::string::npos);
    EXPECT_NE(finite.find("veh___609___.lane_coordinate : 0 .. 22;"), std::string::npos);
    EXPECT_EQ(finite.find("lane_coordinate : integer;"), std::string::npos);
    EXPECT_EQ(legacy.find("lane_coordinate : 0 .. 22;"), std::string::npos);
}

TEST(SmvTemplateTests, AllVehiclesHavePositionUpdates) {
    for (const bool compact : {false, true}) {
        SCOPED_TRACE(compact ? "compact" : "legacy");
        const auto model = expandCompactUcdTemplate(compact ? "" : "@{@UCD_COMPACT_ENCODING=false;}@***********.eval.nil");
        EXPECT_EQ(model.find("@{"), std::string::npos);
        EXPECT_EQ(model.find("#error"), std::string::npos);
        for (int vehicle_id = 0; vehicle_id < 5; ++vehicle_id) {
            const auto vehicle = "veh___6" + std::to_string(vehicle_id) + "9___";
            SCOPED_TRACE(vehicle);
            EXPECT_NE(model.find("next(" + vehicle + ".prev_abs_pos) := " + vehicle + ".abs_pos;"), std::string::npos);
            EXPECT_NE(model.find("next(" + vehicle + ".abs_pos) := case"), std::string::npos);
            if (compact) {
                EXPECT_NE(model.find("#if defined(VFM_TASK7_PARKED_POS_" + std::to_string(vehicle_id) + ")"), std::string::npos);
            }
        }
    }
}

static std::string expandSectionTemplate(const std::string& settings,
    const fs::path& template_path = fs::absolute(fs::path(__FILE__).parent_path().parent_path() / "src/templates")) {

    return vfm::macro::Script::processScript(
        "@{" + template_path.string() + "}@***********.stringToHeap[MY_PATH].nil\n" + R"(
@{@SECTIONS=2; @SEGMENTS=1; @NUMLANES=1; @REACHABILITY_ONLY=true;
  @MODEL_INTERSECTION_GEOMETRY=true;
  @ANGLEGRANULARITY=90; @MAXOUTGOINGCONNECTIONS=1;
  @MINDISTCONNECTIONS=1; @MAXDISTCONNECTIONS=2;
  @MAXDISTENDPOINTS=0; @MIN_TURNING_RADIUS=0;}@***********.eval.nil
)" + settings + R"(
@{EnvModel_Scaling.tpl}@********.include
@{EnvModel_Parameters.tpl}@********.Include
@{EnvModel_Geometry.tpl}@********.include
@{EnvModel_Sections.tpl}@*******.include
@{EnvModel_Reachability.tpl}@********.include.if[@{REACHABILITY_ONLY}@.eval]
)");
}

TEST(SectionTemplateTests, DisabledRadiusEmitsNoRadiusConstraints) {
    const std::string model = expandSectionTemplate("");
    ASSERT_NE(model.find("section_0_end : "), std::string::npos);
    ASSERT_EQ(model.find("@{"), std::string::npos);
    EXPECT_EQ(model.find("min_dist_for_turning_radius"), std::string::npos);
}

TEST(SectionTemplateTests, ExpandedCommentsContainNoApostrophes) {
    const std::string model = expandSectionTemplate("");
    ASSERT_NE(model.find("section_0_end : "), std::string::npos);
    ASSERT_EQ(model.find("@{"), std::string::npos);
    expectSmvCommentsWithoutApostrophes(model);
}

TEST(SectionTemplateTests, FractionalFixedLengthIsScaledBeforeRounding) {
    const std::string model = expandSectionTemplate(R"(
@{@DISTANCESCALING=2000; @GEOMETRYSCALING=2000;}@***********.eval.nil
@{@(1.5)@}@***********.stringToHeap[FIXED_SECTION_LENGTHs].nil
)");
    ASSERT_EQ(model.find("@{"), std::string::npos);
    const auto declaration = model.find("section_0_end : ");
    ASSERT_NE(declaration, std::string::npos);
    EXPECT_NE(model.find("section_0_end : 3 .. 3;"), std::string::npos)
        << model.substr(declaration, 80);
}

static const std::string fixed_quarter_turn_settings = R"(
@{@(0)@@(1)@}@***********.stringToHeap[FIXED_SECTION_IDs].nil
@{@(0)@@(2.5)@}@***********.stringToHeap[FIXED_SECTION_SOURCE_Xs].nil
@{@(0)@@(1.5)@}@***********.stringToHeap[FIXED_SECTION_SOURCE_Ys].nil
@{@(0)@@(90)@}@***********.stringToHeap[FIXED_SECTION_ANGLEs].nil
@{@(1)@@(1)@}@***********.stringToHeap[FIXED_SECTION_LENGTHs].nil
@{@(@(0)@@(@(1)@)@)@@(@(1)@@(@(-1)@)@)@}@***********.stringToHeap[FIXED_SECTION_CONNECTORS].nil
)";

TEST(SectionTemplateTests, GeometryAndDistanceUnitsRemainIndependent) {
    const std::string model = expandSectionTemplate(fixed_quarter_turn_settings + R"(
@{@DISTANCESCALING=4000; @GEOMETRYSCALING=2000;}@***********.eval.nil
)");
    ASSERT_EQ(model.find("@{"), std::string::npos);
    EXPECT_NE(model.find("section_1.source.x : 5 .. 5;"), std::string::npos);
    EXPECT_NE(model.find("section_1.source.y : 3 .. 3;"), std::string::npos);
    EXPECT_NE(model.find("section_1_end : 4 .. 4;"), std::string::npos);
}

TEST(SectionTemplateTests, FixedConnectorsRemainExemptFromMinimumRadius) {
    const std::string unconstrained = expandSectionTemplate(fixed_quarter_turn_settings);
    const std::string constrained = expandSectionTemplate(fixed_quarter_turn_settings + R"(
@{@MIN_TURNING_RADIUS=5;}@***********.eval.nil
)");
    ASSERT_EQ(unconstrained.find("@{"), std::string::npos);
    ASSERT_EQ(constrained.find("@{"), std::string::npos);
    ASSERT_NE(constrained.find("outgoing_connection_0_of_section_0 : 1 .. 1;"),
        std::string::npos);
    const auto unconstrained_start = unconstrained.find("FROZENVAR");
    const auto constrained_start = constrained.find("FROZENVAR");
    ASSERT_NE(unconstrained_start, std::string::npos);
    ASSERT_NE(constrained_start, std::string::npos);
    EXPECT_TRUE(unconstrained.substr(unconstrained_start)
        == constrained.substr(constrained_start))
        << "Fixed connectors should remain exempt from the minimum radius constraint.";
}

TEST(SectionTemplateTests, FeatureOffPreservesLegacySingleLaneArclength) {
    const std::string model = expandSectionTemplate(R"(
@{@DISTANCESCALING=2000; @MINDISTCONNECTIONS=5; @MAXDISTCONNECTIONS=5;}@***********.eval.nil
)");
    ASSERT_EQ(model.find("@{"), std::string::npos);
    ASSERT_EQ(model.find("min_dist_for_turning_radius"), std::string::npos);
    const std::string marker = "angle_from_sec_0_to_sec_1 = 90 & connection_distance_sec_0_to_sec_1 = 5 : ";
    const auto branch_start = model.find(marker);
    ASSERT_NE(branch_start, std::string::npos);
    const auto expression_start = branch_start + marker.size();
    const auto expression_end = model.find(';', expression_start);
    ASSERT_NE(expression_end, std::string::npos);
    const auto expression = vfm::StaticHelper::replaceAll(
        model.substr(expression_start, expression_end - expression_start),
        "connection_distance_sec_0_to_sec_1", "5");
    const int arclength = std::stoi(vfm::macro::Script::processScript(
        "@{trunc(" + expression + ") }@.eval[0]"));
    EXPECT_EQ(arclength, 16);
}

TEST(SectionTemplateTests, DisabledGeometryEmitsNoGeometryOrRadiusConstraints) {
    const std::string model = expandSectionTemplate(R"(
@{@MODEL_INTERSECTION_GEOMETRY=false; @MIN_TURNING_RADIUS=5;}@***********.eval.nil
)");
    ASSERT_NE(model.find("section_0_end : "), std::string::npos);
    ASSERT_EQ(model.find("@{"), std::string::npos);
    EXPECT_EQ(model.find("section_0.source.x"), std::string::npos);
    EXPECT_EQ(model.find("min_dist_for_turning_radius"), std::string::npos);
}

TEST(SectionTemplateTests, UnusedCollisionGeometryEmitsNoStateOrDefinitions) {
    const std::string model = expandSectionTemplate("");
    ASSERT_EQ(model.find("@{"), std::string::npos);
    EXPECT_EQ(model.find("connector_curve_scale :="), std::string::npos);
    EXPECT_EQ(model.find("conn_0_to_1_chord"), std::string::npos);
    EXPECT_EQ(model.find("conn_0_to_1_arc_"), std::string::npos);
}

TEST(SectionTemplateTests, WorkspaceBoundsRespectTheGeometryFlag) {
    const std::string workspace = R"(
@{@(-200)@@(-200)@@(200)@@(200)@}@***********.stringToHeap[WORKSPACE_BOUNDs].nil
)";
    const std::string enabled = expandSectionTemplate(workspace);
    ASSERT_EQ(enabled.find("@{"), std::string::npos);
    EXPECT_NE(enabled.find("conn_0_to_1_chord : integer;"), std::string::npos);
    EXPECT_NE(enabled.find("section_0.source.x >= -200"), std::string::npos);
    const std::string disabled = expandSectionTemplate(workspace + R"(
@{@MODEL_INTERSECTION_GEOMETRY=false;}@***********.eval.nil
)");
    ASSERT_EQ(disabled.find("@{"), std::string::npos);
    EXPECT_EQ(disabled.find("section_0.source.x"), std::string::npos);
    EXPECT_EQ(disabled.find("connector_curve_scale :="), std::string::npos);
}

TEST(SectionTemplateTests, FixedObstacleTransformsPreserveTheirValuesAndBases) {
    const std::string rectangle = R"(
@{@(10)@}@***********.stringToHeap[RECT_OBSTACLES_TL_Xs].nil
@{@(10)@}@***********.stringToHeap[RECT_OBSTACLES_TL_Ys].nil
@{@(12)@}@***********.stringToHeap[RECT_OBSTACLES_BR_Xs].nil
@{@(12)@}@***********.stringToHeap[RECT_OBSTACLES_BR_Ys].nil
)";
    const std::string plain = expandSectionTemplate(rectangle);
    ASSERT_EQ(plain.find("@{"), std::string::npos);
    EXPECT_NE(plain.find("rect_obstacles_tl_x_0 := 10;"), std::string::npos);
    EXPECT_EQ(plain.find("rect_obstacles_shift_kx_0 :"), std::string::npos);
    for (const int geometry_factor : {1, 2}) {
        const std::string model = expandSectionTemplate(rectangle + R"(
@{@(3)@}@***********.stringToHeap[RECT_OBSTACLES_SHIFT_MIN_Xs].nil
@{@(3)@}@***********.stringToHeap[RECT_OBSTACLES_SHIFT_MAX_Xs].nil
@{@(-2)@}@***********.stringToHeap[RECT_OBSTACLES_SHIFT_MIN_Ys].nil
@{@(-2)@}@***********.stringToHeap[RECT_OBSTACLES_SHIFT_MAX_Ys].nil
@{@(1)@}@***********.stringToHeap[RECT_OBSTACLES_GROW_MIN_Ws].nil
@{@(1)@}@***********.stringToHeap[RECT_OBSTACLES_GROW_MAX_Ws].nil
@{@(2)@}@***********.stringToHeap[RECT_OBSTACLES_GROW_MIN_Hs].nil
@{@(2)@}@***********.stringToHeap[RECT_OBSTACLES_GROW_MAX_Hs].nil
)" + "@{@GEOMETRYSCALING=" + std::to_string(geometry_factor * 1000)
            + "; @RECT_OBSTACLES_SHIFT_STEP=1;}@***********.eval.nil\n");
        ASSERT_EQ(model.find("@{"), std::string::npos);
        EXPECT_NE(model.find("rect_obstacles_shift_kx_0 : 3 .. 3;"), std::string::npos);
        EXPECT_NE(model.find("rect_obstacles_shift_ky_0 : -2 .. -2;"), std::string::npos);
        EXPECT_NE(model.find("rect_obstacles_grow_kw_0 : 1 .. 1;"), std::string::npos);
        EXPECT_NE(model.find("rect_obstacles_grow_kh_0 : 2 .. 2;"), std::string::npos);
        EXPECT_NE(model.find("rect_obstacles_tl_x_0 := " + std::to_string(10 * geometry_factor)
            + " + " + std::to_string(geometry_factor) + " * rect_obstacles_shift_kx_0;"), std::string::npos);
        EXPECT_NE(model.find("rect_obstacles_br_y_0 := " + std::to_string(12 * geometry_factor)
            + " + " + std::to_string(geometry_factor)
            + " * (rect_obstacles_shift_ky_0 + rect_obstacles_grow_kh_0);"), std::string::npos);
    }
}

TEST(SectionTemplateTests, RadiusBoundsAreSharedAndUnknownAnglesAreForbidden) {
    const std::string model = expandSectionTemplate(R"(
@{@SECTIONS=3; @SECTIONSMAXLENGTH=2; @MIN_TURNING_RADIUS=2;
  @MAXDISTCONNECTIONS=8; @GEOMETRYSCALING=2000;}@***********.eval.nil
)");
    ASSERT_EQ(model.find("@{"), std::string::npos);
    ASSERT_EQ(model.find("#ERROR"), std::string::npos);
    const std::string declaration = "min_dist_for_turning_radius_at_angle_90 := ";
    const auto first = model.find(declaration);
    ASSERT_NE(first, std::string::npos);
    EXPECT_EQ(model.find(declaration, first + 1), std::string::npos);
    EXPECT_NE(model.find("angle_from_sec_0_to_sec_1 = 90 : min_dist_for_turning_radius_at_angle_90;"), std::string::npos);
    EXPECT_NE(model.find("angle_from_sec_1_to_sec_2 = 90 : min_dist_for_turning_radius_at_angle_90;"), std::string::npos);
    EXPECT_NE(model.find("TRUE : 17;"), std::string::npos);
    EXPECT_LE(std::stoi(model.substr(first + declaration.size())), 16);
}


const std::string tpljson{R"(
{
   "#TEMPLATE": {
      "ALLOW_ZEROLENGTH_SECTIONS": false,
      "ANGLEGRANULARITY": 72,
      "BMC_CNT": 100,
      "BMC_NUMBER_OF_CEXS": 1,
      "CALCULATE_CENTER_GAP": false,
      "CALCULATE_LEFT_GAP": false,
      "CALCULATE_RIGHT_GAP": false,
      "CALCULATE_RIGHT_GAP_REAR": false,
      "DEBUG": false,
      "DISTANCESCALING": 1000,
      "EGOLESS": true,
      "UCD": false,
      "FEASIBILITY": false,
      "KEEP_EGO_FROM_GREEN": false,
      "LANES_MAX_SPEEDS": "@(70)@@(70)@@(70)@@(70)@",
      "LANES_MIN_SPEEDS": "@(-70)@@(-70)@@(-70)@@(-70)@",
      "LTL_MODE": false,
      "MAXACCELEGO": 5,
      "MAXACCELNONEGO": 5,
      "MAXDISTCONNECTIONS": 30,
      "MAXOUTGOINGCONNECTIONS": 1,
      "MINACCELEGO": -1,
      "MINACCELNONEGO": -1,
      "MINDISTCONNECTIONS": 10,
      "MIN_TIME_BETWEEN_LANECHANGES": 0,
      "NONEGOS": 7,
      "NUMLANES": 2,
      "LATERAL_LC_GRANULARITY": 10,
      "MAX_JUMP_OVER_TECHNICAL_LANES": 7,
      "MAX_JUMP_UNTIL_VELOCITY": 3,
      "MIN_JUMP_FROM_VELOCITY": 12,
      "SIMPLE_LC": true,
      "LANE_WIDTH": 400,
      "FORWARD_DRIVING_CAR_IDS": "@(0)@",
      "BACKWARD_DRIVING_CAR_IDS": "@(1)@",
      "SCENGEN_EXISTENTIAL_PROPERTIES": "1-9",
      "SCENGEN_MODE": false,
      "SCENGEN_UNIVERSAL_PROPERTIES": "0-0",
      "SECTIONS": 1,
      "MAXSPEEDNONEGO": 15,
      "MINSTARTSPEEDNONEGO_UCD": 10,
      "MAXSTARTSPEEDNONEGO_UCD": 15,
      "UCD_CONFIG_PRIOS": "1",
      "UCD_MIN_VELOCITY_TO_ALLOW_LC": 1,
      "SECTIONSMAXLENGTH": 10000,
      "SECTIONSMINLENGTH": 10000,
      "SEGMENTS": 1,
      "SEGMENTSMINLENGTH": 10,
      "MODEL_INTERSECTION_GEOMETRY": true,
      "SPEC": "#{ env.cnt == 0 }#",
      "ShowLOG": true,
      "TIMESCALING": 1000,
      "_BP_INCLUDES_FILE_PATH": "../src/examples/ego_less/vfm-includes.txt",
      "_CACHED_PATH": "../tmp/cached",
      "_EXTERNAL_PATH": "../external",
      "_GENERATED_PATH": "../tmp/generated",
      "_ENVMODEL_PATH": "../src/templates",
      "_CEX_FILE_NAME": "debug_trace_array.txt"
   }
}
    )"};

TEST(nuXmvTests, basicRun) {
    vfm::StaticHelper::removeAllFilesSafe(std::filesystem::path("../tmp"));
    vfm::StaticHelper::createDirectoriesSafe(std::string("../tmp"));
    vfm::StaticHelper::createDirectoriesSafe(std::string("../tmp/generated"));
    vfm::StaticHelper::createDirectoriesSafe(std::string("../tmp/cached"));
    vfm::StaticHelper::writeTextToFile(tpljson, "../tmp/envmodel_config.tpl.json");

    const std::string result = vfm::macro::Script::processScript(R"(
        @{../src/templates/}@.stringToHeap[MY_PATH]
        @{../../tmp/envmodel_config.tpl.json}@.generateEnvmodels
        @{../../tmp/envmodel_config.tpl.json}@.runMCJobs[16]
    )");

    ASSERT_EQ(result, R"(
        MY_PATH is set to the following path '/home/okl2abt/very-fast-math/src/templates' which is existing on the file system.
        Envmodel generation finished for '../src/templates//../../tmp/../../tmp/envmodel_config.tpl.json'.
        MC runs finished for '../src/templates//../../tmp/../../tmp/envmodel_config.tpl.json'.
    )");

    fs::path resultfile1 = "../tmp/generated_config_DUMMYVAR=0/debug_trace_array.txt";
    fs::path resultfile2 = "../tmp/generated_config_DUMMYVAR=0/0/preview2/preview2_2.png";
    
    // Verify the generated debug_trace_array.txt is unchanged via a content hash.
    // const std::string trace{ vfm::StaticHelper::readFile(resultfile1) };
    // const auto newval = fnv1a64(trace);
    // ASSERT_EQ(newval, 0x8479eea6bbcd6290ULL) << resultfile1 << " content changed unexpectedly.";

    // Use EXPECT_TRUE so the test continues even if this assertion fails
    EXPECT_TRUE(fs::exists(resultfile1)) << "File does not exist: " << resultfile1;
    EXPECT_TRUE(fs::exists(resultfile2)) << "File does not exist: " << resultfile2;
}

TEST(MCTraceTests, LooksUpLatestValuesWithoutChangingTheTrace) {
    vfm::MCTrace trace;
    trace.setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid);
    trace.addTraceStep({"1.1", {{"position", "10"}, {"constant", "7"}}});
    trace.addTraceStep({"1.2", {{"speed", "2"}}});
    trace.addTraceStep({"1.3", {{"position", "12"}}});
    const auto original = trace.getConstTrace();
    EXPECT_EQ(trace.getLastValueOfVariableAtStep("position", 0), "10");
    EXPECT_EQ(trace.getLastValueOfVariableAtStep("position", 1), "10");
    EXPECT_EQ(trace.getLastValueOfVariableAtStep("position", 2), "12");
    EXPECT_EQ(trace.getLastValueOfVariableAtStep("constant", 20), "7");
    EXPECT_EQ(trace.getLastValueOfVariableAtStep("speed", 0), "-1");
    EXPECT_EQ(trace.getLastValueOfVariableAtStep("position", -1), "-1");
    EXPECT_EQ(trace.getConstTrace(), original);
    vfm::MCTrace empty;
    empty.setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid);
    EXPECT_EQ(empty.getLastValueOfVariableAtStep("missing", 0), "-1");
}

class MortyLiveTests : public ::testing::Test {
protected:
    fs::path original_directory;
    fs::path directory;
    nlohmann::json config;

    void SetUp() override {
        original_directory = fs::current_path();
        directory = fs::temp_directory_path() / ("vfm-morty-live-" + std::to_string(
            std::chrono::steady_clock::now().time_since_epoch().count()));
        fs::create_directories(directory / "morty");
        fs::create_directories(directory / "generated_config_primary");
        fs::create_directories(directory / "generated_config_fallback");
        fs::create_directories(directory / "external/linux64");
        fs::current_path(directory);
        vfm::test::setMortyLiveMode(true);
        config = {
            {"#TEMPLATE", {
                {"UCD_CONFIG_PRIOS", "_config_primary;_config_fallback;"},
                {"UCD_USE_SHORTCUT", false},
                {"_GENERATED_PATH", "./generated"},
                {"_CACHED_PATH", "./cache"},
                {"_EXTERNAL_PATH", "./external"},
                {"_ENVMODEL_PATH", "."},
                {"_CEX_FILE_NAME", "debug_trace_array.txt"}}},
            {"_config_primary", {{"NONEGOS", 1}}},
            {"_config_fallback", {{"NONEGOS", 1}}}
        };
        writeConfig();
        for (const auto& config_name : {"generated_config_primary", "generated_config_fallback"}) {
            const fs::path folder{ config_name };
            vfm::StaticHelper::writeTextToFile("MODULE main\nINVARSPEC FALSE;\n", folder / "main.smv");
            vfm::StaticHelper::writeTextToFile("quit\n", folder / "script.cmd");
            vfm::StaticHelper::writeTextToFile("planner source\n", folder / "planner.cpp_combined.k2");
            vfm::StaticHelper::writeTextToFile("", folder / "debug_trace_array.txt");
            vfm::ScaleDescription scaling;
            scaling.setTimeScalingFactor(2);
            scaling.setDistanceScalingFactor(4);
            vfm::StaticHelper::writeTextToFile(scaling.serialize(), folder / "scaling_info.txt");
        }
    }

    void TearDown() override {
        vfm::test::setMortyLiveMode(false);
        fs::current_path(original_directory);
        fs::remove_all(directory);
    }

    void writeConfig() {
        vfm::StaticHelper::writeTextToFile(config.dump(), "morty/envmodel_config.tpl.json");
        vfm::StaticHelper::writeTextToFile(config.dump(), "morty/envmodel_config.json");
    }

    std::string trace(const int states) {
        std::string result = "Trace Description: test\nTrace Type: Counterexample\n";
        for (int step = 0; step < states; ++step) {
            result += " -> State: 1." + std::to_string(step + 1) + " <-\n";
            if (step == 0) result +=
                " planner.time_scaling = 2000\n planner.distance_scaling = 4000\n"
                " env.lane_width = 400\n env.num_lanes = 2\n env.num_technical_lanes = 4\n"
                " env.section_0.angle = 0\n env.section_0.source.x = 0\n env.section_0.source.y = 0\n"
                " env.section_0_end = 100\n env.veh___609___.v = 20\n"
                " env.veh___609___.on_normalized_lane = 0\n env.veh___609___.on_straight_section = 0\n"
                " env.veh___609___.traversion_from = -1\n env.veh___609___.traversion_to = -1\n";
            result += " env.veh___609___.abs_pos = " + std::to_string(step * 4) + "\n";
        }
        return result;
    }

    std::string positions() {
        return vfm::macro::Script::processScript("@{" + directory.generic_string()
            + "/}@.stringToHeap[MY_PATH].nil@{morty/envmodel_config.tpl.json}@.extractVehPosFromNusmvFile[_config_primary]");
    }

    void installFakeSolvers(const bool fail = false) {
        vfm::StaticHelper::writeTextToFile(
            "#!/bin/sh\nprintf 'kratos\\n' >> kratos_calls.txt\n"
            "for argument in \"$@\"; do\n case \"$argument\" in\n"
            " -output_file=*) output=${argument#-output_file=};;\n esac\ndone\n"
            "printf 'MODULE planner\\n' > \"$output\"\n", "external/linux64/kratos");
        vfm::StaticHelper::writeTextToFile("#!/bin/sh\nprintf 'nuXmv\\n' >> solver_calls.txt\n"
            "ps -o pgid= -p $$ >> solver_process_groups.txt\n"
            "cat trace_fixture.txt\nexit " + std::to_string(fail ? 7 : 0) + "\n", "external/linux64/nuXmv");
        vfm::StaticHelper::writeTextToFile(trace(4), "trace_fixture.txt");
    }

    void solve() {
        vfm::test::convenienceArtifactRunHardcoded(vfm::test::MCExecutionType::mc,
            "./generated_config_primary", "unused", ".", "unused", "./cache", "./external");
    }
};

TEST_F(MortyLiveTests, KeepsErrorsWithoutRecordingDiagnostics) {
    vfm::Failable logger("live-test");
    logger.setOutputLevels(vfm::ErrorLevelEnum::invalid, vfm::ErrorLevelEnum::invalid);
    logger.addDebug("debug");
    logger.addNote("note");
    logger.addWarning("warning");
    logger.addError("error");
    EXPECT_EQ(logger.hasErrorOccurred(vfm::ErrorLevelEnum::debug), 0);
    EXPECT_EQ(logger.hasErrorOccurred(vfm::ErrorLevelEnum::note), 0);
    EXPECT_EQ(logger.hasErrorOccurred(vfm::ErrorLevelEnum::warning), 1);
    EXPECT_EQ(logger.hasErrorOccurred(vfm::ErrorLevelEnum::error), 1);
}

TEST_F(MortyLiveTests, ReturnsStatusWithoutUnusedArtifacts) {
    vfm::StaticHelper::writeTextToFile(trace(4), "generated_config_primary/debug_trace_array.txt");
    EXPECT_EQ(vfm::test::prepareOutputForMortyUCD(0, 0, 0, false),
        "\n_config_primary:0|;\n_config_fallback:|;");
    EXPECT_FALSE(fs::exists("generated_config_primary/future_point_0.txt"));
    EXPECT_FALSE(fs::exists("generated_config_primary/morty_mc_results.txt"));

    vfm::StaticHelper::writeTextToFile(trace(1), "generated_config_primary/debug_trace_array.txt");
    EXPECT_EQ(vfm::test::prepareOutputForMortyUCD(0, 0, 0, false),
        "\n_config_primary:FINISHED\n_config_fallback:|;");
}

TEST_F(MortyLiveTests, PreservesShortcutFilesWhenEnabled) {
    config["#TEMPLATE"]["UCD_USE_SHORTCUT"] = true;
    writeConfig();
    vfm::StaticHelper::writeTextToFile(trace(4), "generated_config_primary/debug_trace_array.txt");
    vfm::test::prepareOutputForMortyUCD(0, 0, 0, false);
    EXPECT_TRUE(fs::exists("generated_config_primary/future_point_0.txt"));
    EXPECT_TRUE(fs::exists("generated_config_primary/future_point_3.txt"));
    EXPECT_FALSE(fs::exists("generated_config_primary/morty_mc_results.txt"));
}

TEST_F(MortyLiveTests, StoresShortcutSecletsOnlyWithSeveralSections) {
    config["#TEMPLATE"]["UCD_USE_SHORTCUT"] = true;
    writeConfig();
    vfm::StaticHelper::writeTextToFile(trace(4), "generated_config_primary/debug_trace_array.txt");
    vfm::test::prepareOutputForMortyUCD(0, 0, 0, false);
    EXPECT_FALSE(vfm::StaticHelper::stringContains(
        vfm::StaticHelper::readFile("generated_config_primary/future_point_1.txt"), "on_straight_section"));

    config["_config_primary"]["SECTIONS"] = 4;
    writeConfig();
    vfm::StaticHelper::writeTextToFile(trace(4), "generated_config_primary/debug_trace_array.txt");
    vfm::test::prepareOutputForMortyUCD(0, 0, 0, false);
    const std::string waypoint{ vfm::StaticHelper::readFile("generated_config_primary/future_point_1.txt") };
    EXPECT_TRUE(vfm::StaticHelper::stringContains(waypoint, "& env.veh___609___.abs_pos=4\n"));
    EXPECT_TRUE(vfm::StaticHelper::stringContains(waypoint, "& env.veh___609___.on_straight_section=0\n"));
    EXPECT_TRUE(vfm::StaticHelper::stringContains(waypoint, "& env.veh___609___.traversion_from=-1\n"));
    EXPECT_TRUE(vfm::StaticHelper::stringContains(waypoint, "& env.veh___609___.traversion_to=-1\n"));
}

TEST_F(MortyLiveTests, KeepsTheSameDrivingPoints) {
    vfm::StaticHelper::writeTextToFile(trace(5), "generated_config_primary/debug_trace_array.txt");
    const auto live_positions = positions();
    config["#TEMPLATE"]["UCD_USE_SHORTCUT"] = true;
    writeConfig();
    const auto complete_positions = positions();
    EXPECT_FALSE(live_positions.empty());
    EXPECT_EQ(std::count(live_positions.begin(), live_positions.end(), '\n'), 6);
    EXPECT_EQ(std::count(complete_positions.begin(), complete_positions.end(), '\n'), 10);
    EXPECT_EQ(complete_positions.substr(0, live_positions.size()), live_positions);
}

TEST_F(MortyLiveTests, ConvertsConnectorGeometryToWorldCoordinates) {
    const std::string connector_trace =
        "Trace Description: test\nTrace Type: Counterexample\n"
        " -> State: 1.1 <-\n"
        " planner.time_scaling = 2000\n planner.distance_scaling = 4000\n"
        " env.lane_width = 400\n env.num_lanes = 2\n env.num_technical_lanes = 4\n"
        " env.section_0.angle = 0\n env.section_0.source.x = 0\n env.section_0.source.y = 0\n"
        " env.section_0_end = 400\n"
        " env.section_1.angle = 0\n env.section_1.source.x = 120\n env.section_1.source.y = 0\n"
        " env.section_1_end = 400\n"
        " env.veh___609___.abs_pos = 40\n env.veh___609___.v = 20\n"
        " env.veh___609___.on_normalized_lane = 0\n env.veh___609___.on_straight_section = -1\n"
        " env.veh___609___.traversion_from = 0\n env.veh___609___.traversion_to = 1\n";
    vfm::StaticHelper::writeTextToFile(connector_trace, "generated_config_primary/debug_trace_array.txt");

    const auto rows = vfm::StaticHelper::split(positions(), "\n");
    ASSERT_FALSE(rows.empty());
    const auto coordinates = vfm::StaticHelper::split(vfm::StaticHelper::replaceAll(rows[0], ";", ""), ",");
    ASSERT_EQ(coordinates.size(), 2);
    EXPECT_NEAR(std::stof(coordinates[0]), 110.0f, 1e-3f);
    EXPECT_NEAR(std::stof(coordinates[1]), 5.0f, 1e-3f);
}

TEST_F(MortyLiveTests, CompactInputConstantsTrackObservationsAndStationaryConstraints) {
    config["#TEMPLATE"]["UCD_ADDONS"] = "INVAR env.veh___629___.v = 0;\n";
    writeConfig();
    const std::string main = "-- TASK7 INPUT CONSTANTS\n-- EO TASK7 INPUT CONSTANTS\n"
        "MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n";
    vfm::StaticHelper::writeTextToFile(main, "generated_config_primary/main.smv");
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_fallback/main.smv");
    vfm::test::prepareInputForMortyUCD("0,10,0,5,0;1,20,4,-5,0;2,42,2,0,0;", -0.5f, 2, 12, "AUTO");
    auto updated = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(updated.find("#define VFM_TASK7_PARKED_POS_2 168\n"), std::string::npos);
    EXPECT_NE(updated.find("#define VFM_TASK7_PARKED_LANE_2 11\n"), std::string::npos);
    EXPECT_EQ(updated.find("#define VFM_TASK7_PARKED_POS_0"), std::string::npos);
    EXPECT_NE(updated.find("INIT env.veh___629___.abs_pos = 168;"), std::string::npos);
    EXPECT_EQ(vfm::StaticHelper::readFile("generated_config_fallback/main.smv").find("VFM_TASK7"), std::string::npos);

    vfm::test::prepareInputForMortyUCD("0,10,0,5,0;1,20,4,-5,0;2,-1,4,0,0;", -0.5f, 2, 12, "AUTO");
    updated = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(updated.find("#define VFM_TASK7_PARKED_POS_2 -4\n"), std::string::npos);
    EXPECT_NE(updated.find("INIT env.veh___629___.abs_pos = -4;"), std::string::npos);
    EXPECT_EQ(updated.find("VFM_TASK7_PARKED_POS_2"), updated.rfind("VFM_TASK7_PARKED_POS_2"));

    config["#TEMPLATE"]["UCD_ADDONS"] = "INVAR env.veh___629___.v >= 0;\n";
    writeConfig();
    vfm::test::prepareInputForMortyUCD("0,10,0,5,0;1,20,4,-5,0;2,43,4,0,0;", -0.5f, 2, 12, "AUTO");
    EXPECT_EQ(vfm::StaticHelper::readFile("generated_config_primary/main.smv").find("VFM_TASK7_PARKED_POS_2"), std::string::npos);
}

TEST_F(MortyLiveTests, RoundsObservedPositionsOnlyWhenEnabled) {
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_primary/main.smv");
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_fallback/main.smv");
    vfm::test::prepareInputForMortyUCD("0,10.2,0,3.3,0;", -0.5f, 2, 12, "AUTO");
    auto main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.abs_pos = 40;"), std::string::npos);

    config["#TEMPLATE"]["UCD_ROUND_INPUTS"] = true;
    writeConfig();
    vfm::test::prepareInputForMortyUCD("0,10.2,0,3.3,0;", -0.5f, 2, 12, "AUTO");
    main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.abs_pos = 41;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.v = 6;"), std::string::npos);
}

TEST_F(MortyLiveTests, ShiftsObservationTowardsPlannedNextStateBeforeSnapping) {
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_primary/main.smv");
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_fallback/main.smv");
    const std::string plan =
        "Trace Description: test\nTrace Type: Counterexample\n -> State: 1.1 <-\n"
        " env.veh___609___.abs_pos = 0\n env.veh___609___.v = 0\n env.veh___609___.is_on_sec_0 = TRUE\n"
        " env.veh___609___.lane_b0 = TRUE\n env.veh___609___.lane_b1 = FALSE\n env.veh___609___.lane_b2 = FALSE\n"
        " -> State: 1.2 <-\n env.veh___609___.abs_pos = 50\n env.veh___609___.v = 10\n"
        " env.veh___609___.lane_b0 = FALSE\n env.veh___609___.lane_b2 = TRUE\n";
    vfm::StaticHelper::writeTextToFile(plan, "generated_config_primary/debug_trace_array.txt");

    // Unshifted: abs_pos 10.2 * 4 = 40.8 -> 40, v 3.3 * 2 = 6.6 -> 6, y = 4.6 -> technical lane 0.05 -> 0.
    vfm::test::prepareInputForMortyUCD("0,10.2,4.6,3.3,0;", 0.0f, 2, 3, "AUTO");
    auto main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.abs_pos = 40;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.v = 6;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.lane_b0;"), std::string::npos);

    config["#TEMPLATE"]["UCD_SHIFT_TO_PLAN_LONG_POS"] = 0.5;
    config["#TEMPLATE"]["UCD_SHIFT_TO_PLAN_VEL"] = 1.0;
    config["#TEMPLATE"]["UCD_SHIFT_TO_PLAN_LAT_POS"] = 0.6;
    writeConfig();
    vfm::test::prepareInputForMortyUCD("0,10.2,4.6,3.3,0;", 0.0f, 2, 3, "AUTO");
    main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.abs_pos = 45;"), std::string::npos);  // 40.8 + 0.5 * 9.2
    EXPECT_NE(main.find("INIT env.veh___609___.v = 10;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.lane_b1;"), std::string::npos);       // 0.05 + 0.6 * 3.95 = 2.42 -> 2 (lane_b1).

    config["#TEMPLATE"]["UCD_SHIFT_TO_PLAN_VEL"] = 1.25; // Differs in size from 1.0: the JSON cache keys on mtime and size.
    writeConfig();
    EXPECT_EXIT(vfm::test::prepareInputForMortyUCD("0,10.2,0,3.3,0;", 0.0f, 2, 3, "AUTO"),
        ::testing::ExitedWithCode(EXIT_FAILURE), "UCD_SHIFT_TO_PLAN_VEL");
}

TEST_F(MortyLiveTests, Task11MapsApproachAndStraightConnectorWithoutTakingTurn) {
    config["#TEMPLATE"]["UCD_EXP_NUM"] = 11;
    writeConfig();
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_primary/main.smv");
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_fallback/main.smv");
    const std::string geometry =
        "Trace Description: test\nTrace Type: Counterexample\n -> State: 1.1 <-\n"
        " env.section_0.angle = 0\n env.section_0.source.x = 0\n env.section_0.source.y = 0\n env.section_0_end = 400\n"
        " env.section_1.angle = 0\n env.section_1.source.x = 118\n env.section_1.source.y = 0\n env.section_1_end = 400\n"
        " env.section_2.angle = 90\n env.section_2.source.x = 109\n env.section_2.source.y = -109\n env.section_2_end = 400\n"
        " env.section_3.angle = 90\n env.section_3.source.x = 109\n env.section_3.source.y = 9\n env.section_3_end = 400\n"
        " env.outgoing_connection_0_of_section_0 = 1\n env.outgoing_connection_1_of_section_0 = 3\n"
        " env.outgoing_connection_0_of_section_2 = 3\n env.outgoing_connection_1_of_section_2 = 1\n"
        " env.veh___609___.on_straight_section = 2\n env.veh___609___.traversion_from = -1\n"
        " env.veh___609___.traversion_to = -1\n -> State: 1.2 <-\n";
    vfm::StaticHelper::writeTextToFile(geometry, "generated_config_primary/debug_trace_array.txt");
    vfm::ScaleDescription scaling;
    scaling.setTimeScalingFactor(2);
    scaling.setDistanceScalingFactor(4);
    for (const auto* section_end : { "section_0_end", "section_1_end", "section_2_end", "section_3_end" }) {
        scaling.add(vfm::VariableScaleDescription{ std::string{ section_end } + ",distance" });
    }
    vfm::StaticHelper::writeTextToFile(scaling.serialize(), "generated_config_primary/scaling_info.txt");

    vfm::test::prepareInputForMortyUCD("0,110.30552,-9.759388,3.2085652,21.083334,1.4197702;", -0.5f, 2, 2, "AUTO");
    auto main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.on_straight_section = 2;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.abs_pos = 388;"), std::string::npos);

    vfm::test::prepareInputForMortyUCD("0,111,-4,0,10,1.5707963;", -0.5f, 2, 2, "AUTO");
    main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.on_straight_section = -1;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.traversion_from = 2;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.traversion_to = 3;"), std::string::npos);
}

TEST_F(MortyLiveTests, Task11MapsTheCarsOwnRouteAndMeasuresTurnsAlongTheirLane) {
    // Car 0 may only turn right from section 0 onto section 3, car 1 only drive straight on to section 1.
    auto& tpl = config["#TEMPLATE"];
    tpl["UCD_EXP_NUM"] = 11;
    tpl["COMPACT_LOCATION_STATE"] = true;
    tpl["NONEGO_ALLOWED_SECTIONS"] = "@(@(0)@@(@(0)@@(3)@)@)@@(@(1)@@(@(0)@@(1)@)@)@";
    tpl["FIXED_SECTION_IDs"] = "@(0)@@(1)@@(2)@@(3)@";
    tpl["FIXED_SECTION_SOURCE_Xs"] = "@(0)@@(130)@@(115)@@(115)@";
    tpl["FIXED_SECTION_SOURCE_Ys"] = "@(0)@@(0)@@(-115)@@(15)@";
    tpl["FIXED_SECTION_ANGLEs"] = "@(0)@@(0)@@(90)@@(90)@";
    tpl["FIXED_SECTION_LENGTHs"] = "@(100)@@(100)@@(100)@@(100)@";
    tpl["FIXED_SECTION_CONNECTORS"] = "@(@(0)@@(@(1)@@(3)@)@)@@(@(1)@@(@(-1)@@(-1)@)@)@@(@(2)@@(@(3)@@(1)@)@)@@(@(3)@@(@(-1)@@(-1)@)@)@";
    writeConfig();
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_primary/main.smv");
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_fallback/main.smv");

    // Lane 2 (lateral coordinate 0) runs on the outside of the turn from the end of section 0, (100, 0), to the start
    // of section 3, (119, 19): 29.2 m, against 23.05 m on the centre line. Both cars are 95% along it.
    const vfm::Vec2D origin{ 100, 0 }, origin_from{ 0, 0 }, target{ 119, 19 }, target_from{ 119, 119 };
    const auto nice = vfm::bezier::getNiceBetweenPoints(origin, origin_from, target, target_from);
    const float length = vfm::bezier::arcLength(1.0f, origin, nice[0], nice[2], target);
    const vfm::Vec2D car = vfm::bezier::pointAtRatio(0.95f, origin, nice[0], nice[2], target);
    const vfm::Vec2D ahead = vfm::bezier::pointAtRatio(0.96f, origin, nice[0], nice[2], target);
    const float heading = std::atan2(ahead.y - car.y, ahead.x - car.x);
    const std::string observation = "0," + std::to_string(car.x) + "," + std::to_string(car.y) + ","
        + std::to_string(8 * std::cos(heading)) + "," + std::to_string(8 * std::sin(heading)) + "," + std::to_string(heading) + ";";
    vfm::test::prepareInputForMortyUCD(observation + observation, 0.0f, 3, 3, "AUTO");

    const auto main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.traversion_from = 0;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.traversion_to = 3;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.lane_b2;"), std::string::npos);
    const std::string position_prefix{ "INIT env.veh___609___.abs_pos = " };
    const auto position_offset = main.find(position_prefix);
    ASSERT_NE(position_offset, std::string::npos);
    EXPECT_NEAR(std::stoi(main.substr(position_offset + position_prefix.size())), 0.95f * length * 4, 1.0f);
    EXPECT_EQ(main.find("INIT env.veh___619___.traversion_to = 3;"), std::string::npos);
    EXPECT_EQ(main.find("INIT env.veh___619___.on_straight_section = 3;"), std::string::npos);
}

TEST_F(MortyLiveTests, Task11MapsFirstObservationUsingTaskOverride) {
    config["#TEMPLATE"]["!UCD"] = true;
    config["#TEMPLATE"]["!UCD_EXP_NUM"] = 11;
    writeConfig();
    fs::create_directory("morty/master_templates");
    vfm::StaticHelper::writeTextToFile(R"({"#TEMPLATE": {
        "FIXED_SECTION_IDs": "@(0)@@(1)@@(2)@@(3)@",
        "FIXED_SECTION_SOURCE_Xs": "@(0)@@(130)@@(115)@@(115)@",
        "FIXED_SECTION_SOURCE_Ys": "@(0)@@(0)@@(-115)@@(15)@",
        "FIXED_SECTION_ANGLEs": "@(0)@@(0)@@(90)@@(90)@",
        "FIXED_SECTION_LENGTHs": "@(100)@@(100)@@(100)@@(100)@"
    }})", "morty/master_templates/task_11.tpl.json");

    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_primary/main.smv");
    vfm::StaticHelper::writeTextToFile("MODULE main\n--ADDONS\n--EO-ADDONS\n--EO-SPEC-STUFF\n", "generated_config_fallback/main.smv");
    vfm::test::prepareInputForMortyUCD("0,115,-90,0,10,1.5707963;", -0.5f, 3, 3, "AUTO");
    const auto main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("INIT env.veh___609___.on_straight_section = 2;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.abs_pos = 84;"), std::string::npos);
    EXPECT_NE(main.find("INIT env.veh___609___.v = 20;"), std::string::npos);
}

TEST_F(MortyLiveTests, CachedEnvModelGetsCurrentScriptAndSpec) {
    vfm::StaticHelper::writeTextToFile("main.tpl\nscript.tpl\n", "EnvModel_IncludeFiles.txt");
    vfm::StaticHelper::writeTextToFile("MODULE main\n--SPEC-STUFF\n-- Working in folder \"@{FULL_GEN_PATH}@.printHeap\".\n"
                                       "@{SPEC}@.printHeap\n--EO-SPEC-STUFF\n", "main.tpl");
    vfm::StaticHelper::writeTextToFile("check -k @{BMC_CNT}@.eval[0]\nquit\n", "script.tpl");
    fs::create_directories("cache/cached_0");
    for (const auto* file : {"EnvModel_IncludeFiles.txt", "main.tpl", "script.tpl"}) fs::copy_file(file, fs::path("cache") / file);
    const std::string stale_main{ "MODULE main\nVAR env : EnvModel;\n--SPEC-STUFF\n-- Working in folder \"./old_target\".\n"
                                  "INVARSPEC MORTY_PLACEHOLDER_SPEC;\n--EO-SPEC-STUFF\n" };
    vfm::StaticHelper::writeTextToFile("MODULE EnvModel\n", "cache/cached_0/EnvModel.smv");
    vfm::StaticHelper::writeTextToFile("", "cache/cached_0/planner.cpp_combined.k2");
    vfm::StaticHelper::writeTextToFile("check -k 50\nquit\n", "cache/cached_0/script.cmd");
    vfm::StaticHelper::writeTextToFile(stale_main, "cache/cached_0/main.smv");
    const auto generate = [this](const bool live, const std::string& spec, const int bound) {
        vfm::test::setMortyLiveMode(live);
        config["_config_primary"]["SPEC"] = spec;
        config["#TEMPLATE"]["BMC_CNT"] = bound;
        writeConfig();
        vfm::test::doParsingRun({"_config_primary", ""}, ".", "EnvModel.tpl", "unused", "generated", "./cache",
                                "./morty/envmodel_config.tpl.json", ".", "test");
        const auto main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
        EXPECT_NE(main.find("VAR env : EnvModel;"), std::string::npos) << main;
        EXPECT_NE(main.find(spec), std::string::npos) << main;
        EXPECT_NE(main.find("\"./generated_config_primary\""), std::string::npos) << main;
        EXPECT_EQ(main.find("MORTY_PLACEHOLDER_SPEC"), std::string::npos) << main;
        EXPECT_EQ(main.find("old_target"), std::string::npos) << main;
        const auto script = vfm::StaticHelper::readFile("generated_config_primary/script.cmd");
        EXPECT_NE(script.find("check -k " + std::to_string(bound) + "\n"), std::string::npos) << script;
    };
    generate(false, "INVARSPEC !(x = 5);", 7);
    generate(true, "LTLSPEC G !(x = 6);", 9);
    EXPECT_EQ(vfm::StaticHelper::readFile("cache/cached_0/main.smv"), stale_main);
    EXPECT_EQ(vfm::StaticHelper::readFile("cache/cached_0/script.cmd"), "check -k 50\nquit\n");
}

#if defined(__linux__)
TEST_F(MortyLiveTests, RegenerationPreservesMortyGoalAndAddons) {
    installFakeSolvers();
    config["#TEMPLATE"]["LTL_MODE"] = false;
    writeConfig();
    fs::remove("generated_config_primary/script.cmd");
    vfm::StaticHelper::writeTextToFile("quit\n", "script.tpl");
    vfm::StaticHelper::writeTextToFile("--SPEC-STUFF\n-- GENERATED HEADER\n--ADDONS\n--EO-ADDONS\nINVARSPEC TRUE;\n--EO-SPEC-STUFF\n", "main.tpl");
    vfm::StaticHelper::writeTextToFile(
        "MODULE main\n--SPEC-STUFF\n--ADDONS\n-- UCD addons --\nINVAR x = 1;\n-- EO UCD addons --\n"
        "--EO-ADDONS\nINVARSPEC !(x = 2);\n-- INIT CONSTRAINTS\nINIT x = 3;\n-- EO INIT CONSTRAINTS\n--EO-SPEC-STUFF\n",
        "generated_config_primary/main.smv");
    vfm::mc::McWorkflow workflow;
    workflow.runMCJob("generated_config_primary", "_config_DUMMYVAR=0", ".", "./morty", "envmodel_config.tpl.json", false);
    const auto main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(main.find("-- GENERATED HEADER"), std::string::npos);
    EXPECT_NE(main.find("INVAR x = 1;"), std::string::npos);
    EXPECT_NE(main.find("INVARSPEC !(x = 2);"), std::string::npos);
    EXPECT_NE(main.find("INIT x = 3;"), std::string::npos);
    EXPECT_EQ(main.find("INVARSPEC TRUE;"), std::string::npos);
    EXPECT_TRUE(fs::exists("solver_calls.txt"));
    vfm::test::setMortyLiveMode(false);
    vfm::StaticHelper::writeTextToFile(vfm::StaticHelper::replaceAll(main, "INVARSPEC !(x = 2);", "INVARSPEC !(x = 4);"),
                                       "generated_config_primary/main.smv");
    workflow.runMCJob("generated_config_primary", "_config_DUMMYVAR=0", ".", "./morty", "envmodel_config.tpl.json", false);
    const auto normal_main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(normal_main.find("-- GENERATED HEADER"), std::string::npos);
    EXPECT_NE(normal_main.find("INVAR x = 1;"), std::string::npos);
    EXPECT_NE(normal_main.find("INVARSPEC !(x = 4);"), std::string::npos);
    EXPECT_NE(normal_main.find("INIT x = 3;"), std::string::npos);
    EXPECT_EQ(normal_main.find("INVARSPEC TRUE;"), std::string::npos);
    vfm::StaticHelper::writeTextToFile(vfm::StaticHelper::replaceAll(normal_main, "INVARSPEC !(x = 4);", "LTLSPEC G !(x = 4);"),
                                       "generated_config_primary/main.smv");
    workflow.runMCJob("generated_config_primary", "_config_DUMMYVAR=0", ".", "./morty", "envmodel_config.tpl.json", false);
    const auto ltl_main = vfm::StaticHelper::readFile("generated_config_primary/main.smv");
    EXPECT_NE(ltl_main.find("LTLSPEC G !(x = 4);"), std::string::npos);
    EXPECT_NE(ltl_main.find("INVAR x = 1;"), std::string::npos);
    EXPECT_NE(ltl_main.find("INIT x = 3;"), std::string::npos);
    EXPECT_EQ(ltl_main.find("INVARSPEC TRUE;"), std::string::npos);
}

TEST_F(MortyLiveTests, ReusesTranslationAndRunsNoFalseSpec) {
    installFakeSolvers();
    solve();
    solve();
    EXPECT_EQ(vfm::StaticHelper::readFile("kratos_calls.txt"), "kratos\n");
    EXPECT_EQ(vfm::StaticHelper::readFile("solver_calls.txt"), "nuXmv\nnuXmv\n");
    EXPECT_EQ(std::stoi(vfm::StaticHelper::readFile("solver_process_groups.txt")), ::getpgrp());
    EXPECT_FALSE(fs::exists("generated_config_primary/debug_trace_array_FALSE.txt"));
    EXPECT_FALSE(fs::exists("generated_config_primary/mc_runtimes.txt"));
    EXPECT_EQ(vfm::StaticHelper::readFile("generated_config_primary/main.smv"), "MODULE main\nINVARSPEC FALSE;\n");

    fs::last_write_time("generated_config_primary/planner.cpp_combined.k2.smv",
        fs::last_write_time("generated_config_primary/planner.cpp_combined.k2") - std::chrono::seconds(1));
    solve();
    EXPECT_EQ(vfm::StaticHelper::readFile("kratos_calls.txt"), "kratos\nkratos\n");
}

TEST_F(MortyLiveTests, FailedSolverCannotSupplyATrajectory) {
    installFakeSolvers(true);
    solve();
    EXPECT_TRUE(vfm::StaticHelper::readFile("generated_config_primary/debug_trace_array.txt").empty());
    EXPECT_EQ(vfm::test::prepareOutputForMortyUCD(0, 0, 0, false),
        "\n_config_primary:|;\n_config_fallback:|;");
}

TEST_F(MortyLiveTests, FailedTranslationIsNotReused) {
    installFakeSolvers();
    vfm::StaticHelper::writeTextToFile("exit 7\n", "external/linux64/kratos", true);
    solve();
    EXPECT_FALSE(fs::exists("generated_config_primary/planner.cpp_combined.k2.smv"));
    EXPECT_FALSE(fs::exists("solver_calls.txt"));
    EXPECT_TRUE(vfm::StaticHelper::readFile("generated_config_primary/debug_trace_array.txt").empty());
}

TEST_F(MortyLiveTests, DispatchesOnlyPrioritizedJobsWithoutPacing) {
    installFakeSolvers();
    fs::create_directories("generated_config_unused");
    vfm::mc::McWorkflow workflow;
    const auto started = std::chrono::steady_clock::now();
    const auto jobs = workflow.runMCJobs("./generated", [](const std::string&) { return true; },
        ".", "./morty", "envmodel_config.tpl.json", 16, false);
    const auto elapsed = std::chrono::steady_clock::now() - started;
    EXPECT_EQ(jobs.size(), 2);
    EXPECT_LT(elapsed, std::chrono::seconds(2));
    EXPECT_EQ(vfm::StaticHelper::readFile("solver_calls.txt"), "nuXmv\nnuXmv\n");
    EXPECT_FALSE(fs::exists("generated_config_unused/debug_trace_array.txt"));
}
#endif

TEST(StaticTests, StaticHelper) { 

    std::string capitalized = vfm::StaticHelper::firstLetterCapital("abcd");
    ASSERT_EQ(capitalized, "Abcd");

}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
