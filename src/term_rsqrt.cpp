//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2022 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "term_rsqrt.h"
#include "term_mult.h"
#include "meta_rule.h"
#if defined(__SSE__) || defined(_M_X64)
#include <xmmintrin.h>
#endif

using namespace vfm;

const OperatorStructure TermRSQRT::my_struct(OutputFormatEnum::prefix, AssociativityTypeEnum::left, OPNUM_RSQRT, PRIO_RSQRT, SYMB_RSQRT, true, true);

TermRSQRT::TermRSQRT(const std::vector<std::shared_ptr<Term>>& t) : TermArith(t) {}
TermRSQRT::TermRSQRT(const std::shared_ptr<Term>& t) : TermRSQRT(std::vector<std::shared_ptr<Term>>{t}) {}

std::shared_ptr<Term> TermRSQRT::getInvPattern(int argNum)
{
   return MathStruct::parseMathStruct("1 / (p_(0) * p_(0))", false)->toTermIfApplicable();
}

OperatorStructure TermRSQRT::getOpStruct() const
{
   return my_struct;
}

float TermRSQRT::eval(const std::shared_ptr<DataPack>& varVals, const std::shared_ptr<FormulaParser> parser, const bool suppress_sideeffects)
{
   if (useAssembly(varVals, suppress_sideeffects)) return assembly_->eval();

   const float value = getOperands()[0]->eval(varVals, parser, suppress_sideeffects);
#if defined(__SSE__) || defined(_M_X64)
   return _mm_cvtss_f32(_mm_rsqrt_ss(_mm_set_ss(value)));
#else
   return 1.0f / std::sqrt(value);
#endif
}

std::shared_ptr<Term> TermRSQRT::copy(const std::shared_ptr<std::map<std::shared_ptr<Term>, std::shared_ptr<Term>>> already_copied) {
   return copySimple<TermRSQRT>(already_copied);
}

std::set<MetaRule> TermRSQRT::getSimplificationRules(const std::shared_ptr<FormulaParser> parser) const
{
   std::set<MetaRule> vec = MathStruct::getSimplificationRules(parser);

   // Better don't do anything here, since it's a fast, rough approximation.

   return vec;
}
