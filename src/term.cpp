//============================================================================================================
// C O P Y R I G H T
//------------------------------------------------------------------------------------------------------------
/// \copyright (C) 2022 Robert Bosch GmbH. All rights reserved.
//============================================================================================================
/// @file

#include "term.h"
#include "term_val.h"
#include "data_pack.h"
#include "parser.h"
#include <string>
#include <sstream>
#include <stdint.h>
#include <cassert>

using namespace vfm;

bool Term::resolveTo(const std::function<bool(std::shared_ptr<MathStruct>)>& match_cond, bool from_left)
{
   // There's nothing to resolve in a Term.
   std::stringstream ss;
   ss << "Term '" << this << " (" << typeid(this).name() << ")" << "' cannot be resolved to subterm.";
   throw std::runtime_error(ss.str());
}

std::shared_ptr<Term> Term::getInvPattern(int argNum)
{
   std::stringstream ss;
   ss << "Term with operator '" << this->getOptor() << " (" << typeid(this).name() << ")" << "' has no inverse.";
   throw std::runtime_error(ss.str());
}

std::shared_ptr<Term> Term::toTermIfApplicable()
{
   return std::dynamic_pointer_cast<Term>(shared_from_this());
}

float Term::constEval(const std::shared_ptr<FormulaParser> parser, const bool suppress_sideeffects)
{
   if (assembly_ && !assembly_->side_effects) return assembly_->eval();

   std::shared_ptr<FormulaParser> p = parser ? parser : SingletonFormulaParser::getInstance();
   std::shared_ptr<DataPack> d = DataPack::getSingleton(); // TODO: This is a compromise which is NOT thread-safe...
   d->reset(); // ...std::make_shared<DataPack> would be a solution, but is very expensive. The way to go, in future, is to send nullptr to eval, and figure it out there.

   return eval(d, p, suppress_sideeffects);
}

Term::Term(const std::vector<std::shared_ptr<Term>>& opds) : MathStruct(opds) {}
